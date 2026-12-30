"""Immutable control tickets across the Windows/WSL file boundary."""
import json


def atomic(path, data):
    tmp = path.with_suffix('.tmp')
    tmp.write_text(json.dumps(data), encoding='ascii')
    tmp.replace(path)


def latest_request(directory, after):
    """Read only the newest published ticket; a locked STOP must not expose an older ARM."""
    try:
        path = max(directory.glob('request-????????????.json'), default=None)
        if path is None:
            return None
        seq = int(path.stem.split('-')[1])
        if seq <= after:
            return None
        return seq, json.loads(path.read_text(encoding='ascii'))
    except (FileNotFoundError, PermissionError, ValueError):
        return None  # Retry on the next poll; keep existing ARM expiration and STOP deadline.
