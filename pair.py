"""Generate a private pair locally. Never commit the header or binaries."""
from pathlib import Path
import argparse, secrets

def mac(value):
    b = bytes.fromhex(value.replace(':','').replace('-',''))
    if len(b) != 6 or b[0] & 1 or not any(b):
        raise argparse.ArgumentTypeError('Expected a unicast station MAC')
    return b

if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('station_a',type=mac)
    p.add_argument('station_b',type=mac)
    args = p.parse_args()
    if args.station_a == args.station_b:
        p.error('two different boards required')
    target = Path(__file__).resolve().parent / 'main' / 'pair_private.h'
    with target.open('x',encoding='ascii') as f:
        for name, raw in [('addr_a',args.station_a),('addr_b',args.station_b),
                          ('pmk',secrets.token_bytes(16)),('lmk',secrets.token_bytes(16))]:
            f.write('static const uint8_t %s[] = {%s};\n' % (name, ','.join(map(str,raw))))
    print('Local pairing created. Keep the header and both firmware images private.')
