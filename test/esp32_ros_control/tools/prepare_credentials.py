"""Generate a private C header; never print SSID/password."""
import argparse
import json
from pathlib import Path
import string

def render_header(config):
    if not isinstance(config, dict) or set(config) != {'ssid', 'password'}:
        raise ValueError('Configuration must contain only ssid and password')
    ssid, password = config['ssid'], config['password']
    if not isinstance(ssid, str) or not isinstance(password, str):
        raise ValueError('Wi-Fi credentials must be strings')
    ssid_bytes = ssid.encode('utf-8')
    if not 1 <= len(ssid_bytes) <= 32 or '\x00' in ssid:
        raise ValueError('SSID must contain 1 to 32 UTF-8 bytes without NUL')
    if not password.isascii() or any(ord(c) < 32 or ord(c) > 126 for c in password):
        raise ValueError('Passphrase must use printable ASCII')
    if not (8 <= len(password) <= 63 or
            (len(password) == 64 and all(c in string.hexdigits for c in password))):
        raise ValueError('Invalid WPA passphrase or PSK length/format')
    def array(name, data):
        return 'static const uint8_t '+name+'[] = {'+','.join(str(b) for b in data)+'};\n'
    return ('/* PRIVATE generated build input: do not publish. */\n'
            '#ifndef WIFI_CREDENTIALS_GENERATED_H\n#define WIFI_CREDENTIALS_GENERATED_H\n'
            '#include <stdint.h>\n'+array('WIFI_SSID_BYTES', ssid_bytes)+
            array('WIFI_PASSWORD_BYTES', password.encode('ascii'))+'#endif\n')

if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--out-header', type=Path, required=True)
    args = parser.parse_args()
    try:
        config = json.loads(args.config.read_text(encoding='utf-8-sig'))
        header = render_header(config)
    except (ValueError, OSError, UnicodeError):
        raise SystemExit('Invalid/unreadable private Wi-Fi configuration; values withheld')
    args.out_header.parent.mkdir(parents=True, exist_ok=True)
    args.out_header.write_text(header, encoding='ascii')
    print('Private credential header generated; values withheld')
