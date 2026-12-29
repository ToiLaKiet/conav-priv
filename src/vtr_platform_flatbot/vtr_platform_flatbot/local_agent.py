import json
from http.client import HTTPConnection


class LocalAgent:
    def __init__(self, port, timeout):
        self.port = port
        self.timeout = timeout

    def request(self, method, path, payload=None):
        connection = HTTPConnection("127.0.0.1", self.port, timeout=self.timeout)
        try:
            headers = {"Content-Type": "application/json"} if payload is not None else {}
            body = json.dumps(payload, allow_nan=False) if payload is not None else None
            connection.request(method, path, body=body, headers=headers)
            response = connection.getresponse()
            if response.status != 200:
                raise OSError(f"Flatbot agent returned HTTP {response.status} for {path}.")
            result = json.loads(response.read(64 * 1024))
            if not isinstance(result, dict) or result.get("ok") is not True:
                raise OSError(f"Flatbot agent did not accept {path}.")
            return result
        finally:
            connection.close()
