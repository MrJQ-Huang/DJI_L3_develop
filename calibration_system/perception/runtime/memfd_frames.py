"""Linux-only sealed NPY frames, served by one lazy, bounded local FD broker.

The socket lives in a private random directory under the exchange. Requests
contain only an exact registered camera/name/hash, never a filesystem lookup.
SOCK_SEQPACKET bounds messages and preserves SCM_RIGHTS message boundaries;
one thread serves at most one client at a time, with a fixed backlog/timeout.
Both peers require the same effective UID via SO_PEERCRED. /proc/self/fd paths
pin the socket directory/inode and avoid AF_UNIX's short absolute-path limit
(also when host and container mount the exchange at different paths).
"""
from array import array
from contextlib import ExitStack
import fcntl
import hashlib
import io
import json
import mmap
import os
import re
import socket
import stat
import struct
import threading
import uuid

from .image_header import MAX_NPY_HEADER_BYTES, npy_frame_layout

IO_TIMEOUT = 0.25
MAX_PACKET = 512
MAX_CAMERAS = 10
_RIGHTS_BYTES = 16 * array("i").itemsize
_ENDPOINT = re.compile(r"\.memfd-[0-9a-f]{32}/frames\.sock")
_FRAME = re.compile(r"(cam(?:[1-9]|10))/frame-[0-9a-f]{32}\.npy")


def _required_seals():
    return (fcntl.F_SEAL_WRITE | fcntl.F_SEAL_GROW |
            fcntl.F_SEAL_SHRINK | fcntl.F_SEAL_SEAL)


def validate_metadata(request):
    """Validate the transport's strict, relative names before any socket I/O."""
    endpoint, name = request.get("image_socket"), request.get("image_path")
    match = _FRAME.fullmatch(name) if isinstance(name, str) else None
    if (not isinstance(endpoint, str) or not _ENDPOINT.fullmatch(endpoint)
            or match is None or match[1] != request.get("camera")):
        raise ValueError("Invalid memfd endpoint or frame name")
    digest = request.get("image_sha256")
    if not isinstance(digest, str) or not re.fullmatch(r"[0-9a-f]{64}", digest):
        raise ValueError("Memfd requires image_sha256")


def _write_all(fd, data):
    with memoryview(data).cast("B") as remaining:
        offset = 0
        while offset < len(remaining):
            written = os.write(fd, remaining[offset:])
            if written <= 0:
                raise OSError("Incomplete memfd write")
            offset += written


def create_frame(image):
    """Return an owned sealed FD and the exact legacy serialized NPY digest.

    Only the small NPY header is serialized to BytesIO. Pixels are written
    directly from the contiguous source buffer; there is no full encoded bytes
    object or disk fallback. Hash the sealed bytes, including the NPY header.
    """
    import numpy as np
    header = io.BytesIO()
    np.lib.format.write_array_header_1_0(header, {
        "descr": "|u1", "fortran_order": False, "shape": image.shape})
    fd = os.memfd_create("perception-npy", os.MFD_CLOEXEC | os.MFD_ALLOW_SEALING)
    try:
        _write_all(fd, header.getvalue())
        _write_all(fd, np.ascontiguousarray(image))
        fcntl.fcntl(fd, fcntl.F_ADD_SEALS, _required_seals())
        if fcntl.fcntl(fd, fcntl.F_GET_SEALS) & _required_seals() != _required_seals():
            raise ValueError("Memfd seals missing")
        with mmap.mmap(fd, 0, access=mmap.ACCESS_READ) as content:
            digest = hashlib.sha256(content).hexdigest()
        return fd, digest
    except BaseException:
        os.close(fd)
        raise


def _same_uid(connection):
    credentials = connection.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED,
                                        struct.calcsize("3i"))
    if struct.unpack("3i", credentials)[1] != os.geteuid():
        raise ValueError("Memfd peer UID mismatch")


def _receive(connection):
    """Return a bounded packet and owned FDs; close all rights on any error."""
    fds = []
    try:
        packet, ancillary, flags, _ = connection.recvmsg(
            MAX_PACKET, socket.CMSG_SPACE(_RIGHTS_BYTES), socket.MSG_CMSG_CLOEXEC)
        for level, kind, data in ancillary:
            if level == socket.SOL_SOCKET and kind == socket.SCM_RIGHTS:
                rights = array("i")
                rights.frombytes(data[:len(data) - len(data) % rights.itemsize])
                fds.extend(rights)
        if flags & (socket.MSG_TRUNC | socket.MSG_CTRUNC) or not packet:
            raise ValueError("Truncated memfd broker message")
        return packet, fds
    except BaseException:
        for fd in fds:
            os.close(fd)
        raise


def _directory(root):
    return os.open(root, os.O_RDONLY | os.O_DIRECTORY | os.O_CLOEXEC | os.O_NOFOLLOW)


class FrameBroker:
    """Own at most ten current camera FDs; construction is publish-only."""

    def __init__(self, root):
        self.endpoint = f".memfd-{uuid.uuid4().hex}/frames.sock"
        self._frames = {}
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None
        self._socket = None
        self._root_fd = self._dir_fd = None
        self._created = False
        try:
            self._root_fd = _directory(root)
            os.mkdir(self.endpoint.split("/")[0], mode=0o700, dir_fd=self._root_fd)
            self._created = True
            self._dir_fd = os.open(self.endpoint.split("/")[0],
                                   os.O_RDONLY | os.O_DIRECTORY | os.O_CLOEXEC | os.O_NOFOLLOW,
                                   dir_fd=self._root_fd)
            self._socket = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
            self._socket.settimeout(IO_TIMEOUT)
            self._socket.bind(f"/proc/self/fd/{self._dir_fd}/frames.sock")
            os.chmod("frames.sock", 0o600, dir_fd=self._dir_fd, follow_symlinks=False)
            self._socket.listen(MAX_CAMERAS)
            self._thread = threading.Thread(target=self._serve, name="perception-memfd", daemon=True)
            self._thread.start()
        except BaseException:
            self.close()
            raise

    def publish(self, camera, name, digest, fd, commit):
        """Consume fd even on failure; commit metadata before replacing old FD.

        The caller holds the camera flock. The registry lock makes the metadata
        commit and replacement indivisible to clients, without a second full FD
        registry or a stale-frame cache.
        """
        retained = False
        try:
            match = _FRAME.fullmatch(name)
            if match is None or match[1] != camera:
                raise ValueError("Invalid memfd registration")
            with self._lock:
                if self._stop.is_set():
                    raise ValueError("Memfd broker closed")
                if camera not in self._frames and len(self._frames) >= MAX_CAMERAS:
                    raise ValueError("Memfd camera limit exceeded")
                commit()
                old = self._frames.get(camera)
                self._frames[camera] = (name, digest, fd)
                retained = True
                if old is not None:
                    os.close(old[2])
        finally:
            if not retained:
                os.close(fd)

    def _serve(self):
        while not self._stop.is_set():
            try:
                connection, _ = self._socket.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            with connection:
                rights = []
                try:
                    connection.settimeout(IO_TIMEOUT)
                    _same_uid(connection)
                    packet, rights = _receive(connection)
                    if rights:
                        raise ValueError("Unexpected client FDs")
                    query = json.loads(packet)
                    if not isinstance(query, dict) or set(query) != {"camera", "image_path", "image_sha256"}:
                        raise ValueError("Invalid memfd broker query")
                    name = query["image_path"]
                    match = _FRAME.fullmatch(name) if isinstance(name, str) else None
                    if match is None or match[1] != query["camera"]:
                        raise ValueError("Invalid memfd frame name")
                    with self._lock:
                        entry = self._frames.get(query["camera"])
                        if entry is None or entry[:2] != (name, query["image_sha256"]):
                            connection.send(b"missing")
                        else:
                            connection.sendmsg([b"ok"], [(socket.SOL_SOCKET, socket.SCM_RIGHTS,
                                                         array("i", [entry[2]]))])
                except (OSError, ValueError, TypeError, RecursionError, UnicodeError):
                    # Invalid/slow clients occupy only this bounded connection.
                    pass
                finally:
                    for fd in rights:
                        os.close(fd)

    def close(self):
        self._stop.set()
        # Attempt every cleanup even if one operation fails. Detach owned FDs
        # first, so a second close never acts on recycled descriptor numbers.
        with ExitStack() as cleanup:
            root_fd, self._root_fd = self._root_fd, None
            dir_fd, self._dir_fd = self._dir_fd, None
            if root_fd is not None:
                cleanup.callback(os.close, root_fd)
            if dir_fd is not None:
                cleanup.callback(os.close, dir_fd)
            if self._created:
                self._created = False
                cleanup.callback(os.rmdir, self.endpoint.split("/")[0], dir_fd=root_fd)
            if dir_fd is not None:
                cleanup.callback(self._unlink_socket, dir_fd)
            with self._lock:
                frames, self._frames = self._frames, {}
            for _, _, fd in frames.values():
                cleanup.callback(os.close, fd)
            if self._thread is not None and self._thread.ident is not None:
                cleanup.callback(self._thread.join)
            if self._socket is not None:
                cleanup.callback(self._socket.close)
                try:
                    self._socket.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass

    @staticmethod
    def _unlink_socket(dir_fd):
        try:
            os.unlink("frames.sock", dir_fd=dir_fd)
        except FileNotFoundError:
            pass


def receive_frame_fd(root, request):
    """Get one CLOEXEC FD from the same-UID broker. Never open image_path."""
    validate_metadata(request)
    root_fd = dir_fd = endpoint_fd = None
    rights = []
    try:
        root_fd = _directory(root)
        directory, filename = request["image_socket"].split("/")
        dir_fd = os.open(directory, os.O_RDONLY | os.O_DIRECTORY | os.O_CLOEXEC | os.O_NOFOLLOW,
                         dir_fd=root_fd)
        info = os.fstat(dir_fd)
        if info.st_uid != os.geteuid() or stat.S_IMODE(info.st_mode) & 0o077:
            raise ValueError("Unsafe memfd socket directory")
        endpoint_fd = os.open(filename, os.O_PATH | os.O_CLOEXEC | os.O_NOFOLLOW, dir_fd=dir_fd)
        info = os.fstat(endpoint_fd)
        if not stat.S_ISSOCK(info.st_mode) or info.st_uid != os.geteuid():
            raise ValueError("Unsafe memfd socket endpoint")
        with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as connection:
            connection.settimeout(IO_TIMEOUT)
            # Connect to the validated socket inode itself. Even replacing the
            # leaf with a symlink after open cannot redirect this connection.
            connection.connect(f"/proc/self/fd/{endpoint_fd}")
            _same_uid(connection)
            query = {key: request[key] for key in ("camera", "image_path", "image_sha256")}
            connection.send(json.dumps(query, separators=(",", ":")).encode("ascii"))
            packet, rights = _receive(connection)
            if packet != b"ok" or len(rights) != 1:
                raise ValueError("Memfd frame unavailable or invalid FD response")
        return rights.pop()
    except OSError as exc:
        raise ValueError("Memfd frame unavailable") from exc
    finally:
        for fd in rights:
            os.close(fd)
        for fd in (endpoint_fd, dir_fd, root_fd):
            if fd is not None:
                os.close(fd)


class _NpyMapping(mmap.mmap):
    """The common NPY parser uses only bounded header slices and buffer reads."""
    def startswith(self, prefix):
        return self[:len(prefix)] == prefix


def snapshot_frame(root, request, *, max_pixels):
    """Return a read-only uint8 ndarray retaining its mmap after FD/producer close."""
    import numpy as np
    fd = receive_frame_fd(root, request)
    content = None
    try:
        try:
            seals = fcntl.fcntl(fd, fcntl.F_GET_SEALS)
        except OSError as exc:
            raise ValueError("Invalid memfd seals") from exc
        if seals & _required_seals() != _required_seals():
            raise ValueError("Memfd seals missing")
        # Inspect size only after verifying immutability. A hostile sender could
        # otherwise resize and seal between fstat and F_GET_SEALS, leaving us
        # hashing a prefix of the actual sealed file (or mapping beyond EOF).
        info = os.fstat(fd)
        if (not stat.S_ISREG(info.st_mode) or info.st_uid != os.geteuid()
                or not 10 <= info.st_size <= max_pixels * 3 + MAX_NPY_HEADER_BYTES + 12):
            raise ValueError("Invalid memfd frame size or type")
        content = _NpyMapping(fd, info.st_size, access=mmap.ACCESS_READ)
        width, height, offset = npy_frame_layout(content)
        if width * height > max_pixels or (width, height) != (request["width"], request["height"]):
            raise ValueError("Memfd image dimensions do not match metadata or max_pixels")
        if hashlib.sha256(content).hexdigest() != request["image_sha256"]:
            raise ValueError("Frame content hash does not match request")
        # NumPy's base memoryview owns the mapping. No FD or broker lifetime is
        # needed after this point; ACCESS_READ also forbids setflags(write=True).
        frame = np.frombuffer(content, dtype=np.uint8, offset=offset).reshape(height, width, 3)
        content = None
        return frame
    finally:
        try:
            if content is not None:
                content.close()
        finally:
            os.close(fd)
