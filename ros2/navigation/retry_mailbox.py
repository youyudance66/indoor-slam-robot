"""One-shot operator retry; separate from the authenticated ARM/STOP tickets."""
import json
import re
import time
import uuid

from control_mailbox import atomic

OFFER = 'retry-offer.json'
REQUEST_MAX_NS = 750_000_000


def read_json(path):
    try:
        data = json.loads(path.read_text(encoding='ascii'))
        return data if isinstance(data, dict) else None
    except (OSError, ValueError):
        return None


def read_offer(directory):
    offer = read_json(directory/OFFER)
    token = offer.get('token') if offer else None
    if isinstance(token, str) and re.fullmatch('[0-9a-f]{32}', token) and type(offer.get('goal')) is int:
        return offer
    return None


def request_retry(directory, offer):
    # Bind the click to the exact offer the operator saw. Never target a newer offer.
    if offer is None or (directory/'finish').exists() or read_offer(directory) != offer:
        return False
    atomic(directory/f"retry-request-{offer['token']}.json", {'requested_ns': time.time_ns()})
    return True


class RetryMailbox:
    def __init__(self, directory):
        self.directory = directory
        self.offer_path = directory/OFFER
        self.token = None
        self.published = self.offer_path.exists()
        self.revoke()

    def open(self, goal):
        if self.token is not None:
            return False
        token = uuid.uuid4().hex
        try:
            atomic(self.offer_path, {'goal': goal, 'token': token})
        except OSError:
            return False
        self.token, self.published = token, True
        return True

    def revoke(self):
        token, self.token = self.token, None
        if self.published:
            try:
                self.offer_path.unlink(missing_ok=True)
                self.published = False
            except OSError:
                pass  # Invalidated in memory even if Windows briefly holds the file open.
        if token:
            try:
                (self.directory/f'retry-request-{token}.json').unlink(missing_ok=True)
            except OSError:
                pass

    def take(self):
        if self.token is None or (self.directory/'finish').exists():
            return False
        request_path = self.directory/f'retry-request-{self.token}.json'
        request = read_json(request_path)
        stamp = request.get('requested_ns') if request else None
        if type(stamp) is not int or not 0 <= time.time_ns()-stamp <= REQUEST_MAX_NS:
            return False
        self.revoke()
        return True
