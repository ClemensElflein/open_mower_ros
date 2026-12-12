"""Loopback-only browser access to the authorized local MQTT owner channel."""

import json
import secrets
import threading
import time
import uuid
from collections import deque
from http.cookies import CookieError, SimpleCookie
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import paho.mqtt.client as mqtt
from ament_index_python.packages import get_package_share_directory

from .owner import OWNER_METHODS

#: Lifetime in seconds of each signed-in browser session.
TTL_SECONDS = 12 * 60
#: Upper bound on simultaneous owner connections maintained by the browser server.
MAX_SESSIONS = 4
#: Browser cookie identifying an in-memory owner session.
COOKIE = 'openmower_owner'
#: Loopback route prefix shared by owner operations and the session cookie.
API = '/owner/api/'
#: Public UI routes mapped to installed filenames and response media types.
ASSETS = {'/': ('index.html', 'text/html'), '/app.css': ('app.css', 'text/css'),
          '/app.js': ('app.js', 'application/javascript'),
          '/consent.mjs': ('consent.mjs', 'application/javascript')}
#: Browser resource and framing policy sent with owner responses.
CSP = ("default-src 'none'; script-src 'self'; style-src 'self'; "
       "connect-src 'self'; frame-ancestors 'none'; form-action 'self'; base-uri 'none'")


class OwnerError(Exception):
    """Request failure with an HTTP status and a message suitable for the local UI."""

    def __init__(self, status, message):
        """Attach the response status to an operator-facing error."""
        super().__init__(message)
        self.status = status


class OwnerSession:
    """Connect a browser session to the local broker's owner RPC channel."""

    def __init__(self, host, port, prefix, tls, username, password):
        """Start the MQTT client and establish the session's fixed expiration time."""
        self.expires = time.monotonic() + TTL_SECONDS
        self.request_topic = prefix + 'owner/rpc/request'
        self.response_topic = prefix + 'owner/rpc/response'
        self.connected = False
        self.ready = threading.Event()
        self.call_lock = threading.Lock()
        self.answer_ready = threading.Event()
        self.answer = None
        self.request_id = None
        self.client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2,
                                  client_id='openmower-owner-' + uuid.uuid4().hex)
        self.client.username_pw_set(username, password)
        if tls:
            self.client.tls_set()
        self.client.on_connect = self.on_connect
        self.client.on_subscribe = self.on_subscribe
        self.client.on_disconnect = self.on_disconnect
        self.client.on_message = self.on_message
        self.client.connect_async(host, port, keepalive=10)
        self.client.loop_start()

    def on_connect(self, client, _userdata, _flags, reason, _properties):
        """Subscribe to replies on connection or wake the login waiter on failure."""
        if reason.is_failure:
            self.ready.set()
        else:
            client.subscribe(self.response_topic)

    def on_subscribe(self, _client, _userdata, _mid, reasons, _properties):
        """Mark the session usable only after the broker accepts the response subscription."""
        self.connected = bool(reasons and all(not reason.is_failure for reason in reasons))
        self.ready.set()

    def on_disconnect(self, *_args):
        """Invalidate the connection and release any login or reply waiters."""
        self.connected = False
        self.ready.set()
        self.answer_ready.set()

    def on_message(self, _client, _userdata, msg):
        """Wake the pending call only for a matching, non-retained JSON response."""
        if msg.retain:
            return
        try:
            response = json.loads(msg.payload)
        except (ValueError, RecursionError):
            return
        if isinstance(response, dict) and response.get('id') == self.request_id:
            self.answer = response
            self.answer_ready.set()

    def call(self, method, params):
        """Send one owner RPC at a time and wait up to seven seconds for its reply."""
        if not self.connected:
            raise OwnerError(503, 'Local owner broker connection is unavailable.')
        if not self.call_lock.acquire(blocking=False):
            raise OwnerError(409, 'Wait for the current owner request to finish.')
        try:
            self.answer = None
            self.answer_ready.clear()
            self.request_id = uuid.uuid4().hex
            payload = json.dumps({'jsonrpc': '2.0', 'id': self.request_id,
                                  'method': method, 'params': params}, allow_nan=False)
            outgoing = self.client.publish(self.request_topic, payload, qos=0, retain=False)
            if outgoing.rc or not self.answer_ready.wait(7) or self.answer is None:
                raise OwnerError(503, 'The local gateway did not answer the owner request.')
            return self.answer
        finally:
            self.request_id = None
            self.call_lock.release()

    def close(self):
        """Disconnect this session and stop the MQTT network thread."""
        self.client.disconnect()
        self.client.loop_stop()


class OwnerServer(ThreadingHTTPServer):
    """Serve installed owner UI assets and manage local browser sessions on loopback."""

    #: Allow shutdown to proceed while browser request threads finish.
    daemon_threads = True

    def __init__(self, http_port, broker_host, broker_port, prefix, tls):
        """Load the asset allowlist and start the HTTP server on the requested local port."""
        self.broker = (broker_host, broker_port, prefix, tls)
        self.sessions = {}
        self.lock = threading.Lock()
        self.attempts = deque()
        root = Path(get_package_share_directory('openmower_gateway')) / 'owner_ui'
        self.assets = {url: ((root / name).read_bytes(), content_type + '; charset=utf-8')
                       for url, (name, content_type) in ASSETS.items()}
        super().__init__(('127.0.0.1', http_port), OwnerHandler)
        self.authority = f'127.0.0.1:{self.server_port}'
        self.origin = 'http://' + self.authority
        self.runner = threading.Thread(target=self.serve_forever, daemon=True)
        self.runner.start()

    def service_actions(self):
        """Remove expired sessions under lock, then close their MQTT connections."""
        now = time.monotonic()
        with self.lock:
            expired = [self.sessions.pop(token) for token, session in list(self.sessions.items())
                       if session.expires <= now]
        for session in expired:
            session.close()

    def login(self, data):
        """Check broker access and owner capabilities before registering a limited session."""
        username, password = data.get('username'), data.get('password')
        if (not isinstance(username, str) or not 1 <= len(username) <= 128 or
                not isinstance(password, str) or not 1 <= len(password) <= 256):
            raise OwnerError(400, 'Enter the local broker owner credentials.')
        now = time.monotonic()
        with self.lock:
            while self.attempts and self.attempts[0] + 30 < now:
                self.attempts.popleft()
            if len(self.attempts) >= 6:
                raise OwnerError(429, 'Wait before trying to sign in again.')
            if len(self.sessions) >= MAX_SESSIONS:
                raise OwnerError(429, 'Close another owner session or wait for it to expire.')
            self.attempts.append(now)
        session = OwnerSession(*self.broker, username, password)
        token = secrets.token_urlsafe(32)
        try:
            if not session.ready.wait(3) or not session.connected:
                raise OwnerError(401, 'Local broker sign-in failed.')
            methods = session.call('rpc.methods', {}).get('result', [])
            if not {'params.save', 'telemetry.set'}.issubset(methods):
                raise OwnerError(401, 'The account cannot use the local owner channel.')
            with self.lock:
                if len(self.sessions) >= MAX_SESSIONS:
                    raise OwnerError(429, 'Close another owner session or wait for it to expire.')
                self.sessions[token] = session
        except OwnerError:
            session.close()
            raise
        return token

    def get_session(self, token):
        """Return the matching session only while its fixed lifetime remains valid."""
        with self.lock:
            session = self.sessions.get(token)
            return session if session is not None and session.expires > time.monotonic() else None

    def logout(self, token):
        """Remove a browser session and close its broker connection if present."""
        with self.lock:
            session = self.sessions.pop(token, None)
        if session is not None:
            session.close()

    def close(self):
        """Stop serving requests and release all remaining owner sessions."""
        self.shutdown()
        self.server_close()
        self.runner.join(timeout=1)
        with self.lock:
            sessions = list(self.sessions.values())
            self.sessions.clear()
        for session in sessions:
            session.close()


class OwnerHandler(BaseHTTPRequestHandler):
    """Serve the owner UI and dispatch same-origin JSON operations."""

    def setup(self):
        """Bound socket waits before initializing the HTTP request streams."""
        self.request.settimeout(8)
        super().setup()

    def log_message(self, *_args):
        """Suppress request logging to keep local owner data out of access logs."""
        pass

    def reply(self, status, content, content_type='application/json', cookie=None):
        """Write a non-cacheable owner response and optionally set or clear its cookie."""
        self.send_response(status)
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(content)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Security-Policy', CSP)
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.send_header('Referrer-Policy', 'no-referrer')
        if cookie is not None:
            value, age = cookie
            self.send_header('Set-Cookie',
                             f'{COOKIE}={value}; Path={API}; Max-Age={age}; Secure; HttpOnly; SameSite=Strict')
        self.end_headers()
        self.wfile.write(content)

    def finish_json(self, status, value, cookie=None):
        """Encode a JSON result as UTF-8 and apply the shared response policy."""
        self.reply(status, json.dumps(value, ensure_ascii=False).encode(), cookie=cookie)

    def do_GET(self):
        """Serve only installed asset routes addressed to the configured loopback host."""
        if self.headers.get('Host') != self.server.authority:
            self.finish_json(403, {'error': 'Open the owner view on its loopback address.'})
        elif resource := self.server.assets.get(self.path):
            self.reply(200, *resource)
        else:
            self.finish_json(404, {'error': 'Page not found.'})

    def do_POST(self):
        """Translate owner results and request errors into JSON responses."""
        try:
            result, cookie = self.post()
            self.finish_json(200, result, cookie)
        except OwnerError as error:
            self.finish_json(error.status, {'error': str(error)})
        except (ValueError, RecursionError):
            self.finish_json(400, {'error': 'Invalid owner request.'})

    def post(self):
        """Check origin and JSON bounds before handling login, logout or an allowed RPC."""
        if (self.headers.get('Host') != self.server.authority or
                self.headers.get('Origin') != self.server.origin or
                self.headers.get('Sec-Fetch-Site', 'same-origin') != 'same-origin'):
            raise OwnerError(403, 'Owner requests must come from this page.')
        if self.headers.get('Transfer-Encoding') or self.headers.get_content_type() != 'application/json':
            raise OwnerError(400, 'Owner requests must use JSON.')
        length = int(self.headers.get('Content-Length', '0'))
        if not 1 <= length <= 16_384:
            raise OwnerError(400, 'Invalid owner request size.')
        data = json.loads(self.rfile.read(length))
        if not isinstance(data, dict):
            raise ValueError('Expected object')
        if self.path == API + 'login':
            token = self.server.login(data)
            return {'signed_in': True}, (token, TTL_SECONDS)
        try:
            cookies = SimpleCookie(self.headers.get('Cookie', ''))
        except CookieError:
            cookies = {}
        token = cookies[COOKIE].value if COOKIE in cookies else None
        session = self.server.get_session(token)
        if session is None:
            raise OwnerError(401, 'Sign in to the local owner view.')
        if self.path == API + 'logout':
            self.server.logout(token)
            return {'signed_in': False}, ('', 0)
        if self.path != API + 'rpc':
            raise OwnerError(404, 'Owner endpoint not found.')
        method, params = data.get('method'), data.get('params', {})
        if not isinstance(method, str) or method not in OWNER_METHODS or not isinstance(params, dict):
            raise OwnerError(400, 'Unknown owner operation.')
        return session.call(method, params), None
