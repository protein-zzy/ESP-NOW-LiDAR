"""Duplex USB client. Only an explicit, time-limited command requests movement."""
import argparse
import binascii
import secrets
import struct
import time
from contextlib import nullcontext

def crc8(data):
    value=0
    for b in data:
        value ^= b
        for _ in range(8):
            value=((value<<1) ^ (0x4d if value&128 else 0)) & 255
    return value

def control(seq, speed=0, turn=0, kind=1):
    if kind not in (1,2,3,4) or abs(speed)>100 or abs(turn)>100:
        raise ValueError('Invalid control')
    head=struct.pack('<2sBIbbB',b'LC',kind,seq & 0xffffffff,speed,turn,0)
    return head+struct.pack('<H',binascii.crc_hqx(head,0xffff))

class Decoder:
    def __init__(self):
        self.buf=bytearray()
        self.discarded=0

    def push(self,data):
        self.buf.extend(data)
        while len(self.buf)>=2:
            lidar=self.buf[:2]==b'\x54\x2c'
            ctl=self.buf[:2]==b'LC'
            size=47 if lidar else 12
            if lidar or ctl:
                if len(self.buf)<size: break
                p=bytes(self.buf[:size])
                if lidar and crc8(p[:-1])==p[-1]:
                    del self.buf[:size]
                    yield ('scan',p)
                    continue
                if ctl and p[2] in (2,3,4) and p[9]==0 and binascii.crc_hqx(p[:10],0xffff)==int.from_bytes(p[10:],'little'):
                    seq,v,w=struct.unpack_from('<Ibb',p,3)
                    if abs(v)<=100 and abs(w)<=100:
                        del self.buf[:size]
                        yield ('reply',(p[2],seq,v,w))
                        continue
            self.discarded+=1
            del self.buf[0]

def run(port,seconds,speed=0,turn=0,output=None,clock=time.monotonic,verbose=True):
    dec=Decoder()
    counters=dict(frames=0,sent=0,forwarded=0,stm_reply=0,timeouts=0,moving=0)
    start=clock()
    tick=0
    seq=secrets.randbits(32)
    last_ack=None
    outstanding={}
    report=start+1
    def send(v,w):
        nonlocal seq
        seq=(seq+1)&0xffffffff
        data=control(seq,v,w)
        if port.write(data)!=len(data): raise IOError('short serial write')
        outstanding[seq]=(clock(),v,w)
        if len(outstanding)>6: del outstanding[next(iter(outstanding))]
    def receive():
        nonlocal last_ack
        for kind,value in dec.push(port.read(min(2048,max(1,port.in_waiting)))):
            if kind=='scan':
                if output is not None: output.write(value)
                counters['frames']+=1
                continue
            typ,idx,v,w=value
            if typ==2:
                item=outstanding.pop(idx,None)
                if item and item[1:]==(v,w) and clock()-item[0]<0.25:
                    last_ack=clock()
                    counters['forwarded']+=1
            elif typ==3:
                counters['stm_reply']+=1
                if verbose: print('STM32',idx,v,w)
            elif typ==4:
                last_ack=None
                counters['timeouts']+=1
    try:
        while (now:=clock())-start<seconds:
            if now>=start+tick/10:
                # No burst catch-up after a host stall. Never move without a recent A reply.
                tick=max(tick+1,int((now-start)*10)+1)
                armed=last_ack is not None and now-last_ack<0.25
                send(speed if armed else 0,turn if armed else 0)
                counters['sent']+=1
                if armed and (speed or turn): counters['moving']+=1
            receive()
            if verbose and now>=report:
                print('elapsed %.1f s' % (now-start),counters,flush=True)
                report=now+1
    finally:
        # Stop before returning, including on Ctrl+C. MCU must enforce its own watchdog.
        for _ in range(3):
            send(0,0)
            until=clock()+0.1
            while clock()<until: receive()
    counters['discarded_bytes']=dec.discarded
    return counters

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('port')
    p.add_argument('--seconds',type=float,default=10)
    p.add_argument('--speed',type=int,default=0)
    p.add_argument('--turn',type=int,default=0)
    p.add_argument('--out',help='new file for CRC-valid raw frames only')
    a=p.parse_args()
    if not (0.1<=a.seconds<=86400 and max(abs(a.speed),abs(a.turn))<=100):
        p.error('duration 0.1..86400 s, controls -100..100')
    if (a.speed or a.turn) and a.seconds>3:
        p.error('limit each movement request to 3 seconds or less')
    import serial
    with open(a.out,'xb') if a.out else nullcontext() as f:
        with serial.Serial(a.port,460800,timeout=0.005,write_timeout=0.06) as s:
            print(run(s,a.seconds,a.speed,a.turn,f))
