from pathlib import Path
import io,sys,unittest,struct
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'pc'))
from bridge import Decoder,control,crc8,run

def scan(n):
    b=b'\x54\x2c'+bytes([n])*44
    return b+bytes([crc8(b)])

class Port:
    """Virtual 5 ms reads, one 10 Hz reply per command, 360 radar frames/s."""
    def __init__(self,drop=False):
        self.received=[]
        self.drop=drop
        self.t=0
        self.buf=bytearray()
        self.generated=0
    @property
    def in_waiting(self):return len(self.buf)
    def write(self,data):
        seq,x,y=struct.unpack_from('<Ibb',data,3)
        assert data==control(seq,x,y)
        self.received.append((self.t,x,y))
        if not self.drop or self.t<400:
            self.buf.extend(control(seq,x,y,2))
        return len(data)
    def read(self,n):
        self.t+=5
        while self.generated<self.t*360//1000:
            self.buf.extend(scan(self.generated%256))
            self.generated+=1
        part=bytes(self.buf[:n])
        del self.buf[:n]
        return part

class TestBridge(unittest.TestCase):
    def test_resync(self):
        f=scan(23)
        bad=bytearray(f)
        bad[22]^=1
        pkt=control(0xffffffff,-100,100,3)
        stream=b'logL'+bytes(bad)+f+pkt[:-1]+pkt+f
        for size in range(1,66):
            dec=Decoder()
            out=[x for i in range(0,len(stream),size) for x in dec.push(stream[i:i+size])]
            self.assertEqual(out,[('scan',f),('reply',(3,4294967295,-100,100)),('scan',f)])
    def test_range(self):
        self.assertRaises(ValueError,control,0,101)
        self.assertEqual(control(0x100000000),control(0))
    def test_duplex(self):
        s=Port()
        out=io.BytesIO()
        stats=run(s,10,output=out,clock=lambda:s.t/1000,verbose=False)
        self.assertEqual(stats['sent'],100)
        self.assertEqual(stats['forwarded'],103)
        self.assertEqual(stats['discarded_bytes'],0)
        self.assertEqual([t for t,_,_ in s.received[:100]],list(range(0,10000,100)))
        self.assertGreaterEqual(stats['frames'],3600)
        self.assertEqual(out.getvalue(),b''.join(scan(i%256) for i in range(stats['frames'])))
    def test_missing_reply(self):
        s=Port(True)
        run(s,2,25,-5,clock=lambda:s.t/1000,verbose=False)
        self.assertEqual(s.received[0],(0,0,0))
        self.assertEqual(s.received[1],(100,25,-5))
        self.assertTrue(all(x==y==0 for t,x,y in s.received if t>=600))
        self.assertEqual(len(s.received),23)

if __name__=='__main__':unittest.main()
