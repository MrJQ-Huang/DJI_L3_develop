"""Read runtime NPY/PNG/JPEG dimensions before allocating or mapping pixels.

The wire format accepts uint8 HWC BGR NPY and PNG/JPEG. Unknown formats fail closed
until a bounded header reader is provided; the filename extension is ignored.
PNG IHDR: https://www.w3.org/TR/png-3/#11IHDR
JPEG SOF: https://github.com/libjpeg-turbo/libjpeg-turbo/blob/main/src/jdmarker.c
NPY: https://numpy.org/doc/stable/reference/generated/numpy.lib.format.html
"""
import ast
import struct
import zlib

NPY_MAGIC = b"\x93NUMPY"
MAX_NPY_HEADER_BYTES = 4096


def npy_frame_layout(encoded):
    """Return (width, height, data_offset) for a non-pickled C-order BGR frame.

    Parse only a bounded literal header. Never call np.load on untrusted NPY:
    an object dtype, oversized shape, or truncated payload is rejected first.
    """
    if len(encoded) < 10 or not encoded.startswith(NPY_MAGIC):
        raise ValueError("Invalid NPY frame header")
    version = tuple(encoded[6:8])
    if version == (1, 0):
        header_size = struct.unpack_from("<H", encoded, 8)[0]
        start, encoding = 10, "latin1"
    elif version in ((2, 0), (3, 0)) and len(encoded) >= 12:
        header_size = struct.unpack_from("<I", encoded, 8)[0]
        start, encoding = 12, "utf-8" if version == (3, 0) else "latin1"
    else:
        raise ValueError("Unsupported NPY frame version")
    offset = start + header_size
    if not 0 < header_size <= MAX_NPY_HEADER_BYTES or offset > len(encoded):
        raise ValueError("Invalid NPY frame header size")
    try:
        header = ast.literal_eval(encoded[start:offset].decode(encoding).strip())
    except (ValueError, SyntaxError, UnicodeError, RecursionError) as exc:
        raise ValueError("Invalid NPY frame header") from exc
    if (not isinstance(header, dict) or set(header) != {"descr", "fortran_order", "shape"}
            or header["descr"] != "|u1" or header["fortran_order"] is not False):
        raise ValueError("NPY frames require C-order uint8 pixels; object arrays are forbidden")
    shape = header["shape"]
    if (not isinstance(shape, tuple) or len(shape) != 3
            or any(type(n) is not int or n <= 0 for n in shape) or shape[2] != 3):
        raise ValueError("NPY frame requires HWC BGR dimensions")
    height, width, _ = shape
    if offset + height * width * 3 != len(encoded):
        raise ValueError("NPY payload size does not match dimensions")
    return width, height, offset


def encoded_image_dimensions(encoded):
    """Return (width, height) from an encoded header, using constant memory."""
    if encoded.startswith(b"\x89PNG\r\n\x1a\n"):
        if len(encoded) < 33 or encoded[8:16] != b"\x00\x00\x00\rIHDR":
            raise ValueError("Invalid PNG IHDR")
        if zlib.crc32(encoded[12:29]) != struct.unpack_from(">I", encoded, 29)[0]:
            raise ValueError("Invalid PNG IHDR checksum")
        width, height = struct.unpack_from(">II", encoded, 16)
        if not 0 < width <= 0x7fffffff or not 0 < height <= 0x7fffffff:
            raise ValueError("Invalid PNG dimensions")
        return width, height
    if not encoded.startswith(b"\xff\xd8"):
        raise ValueError("Runtime frames must use NPY, PNG or JPEG encoding")
    offset = 2
    sof_markers = {0xc0, 0xc1, 0xc2, 0xc3, 0xc5, 0xc6, 0xc7,
                   0xc9, 0xca, 0xcb, 0xcd, 0xce, 0xcf}
    while offset < len(encoded):
        if encoded[offset] != 0xff:
            raise ValueError("Invalid JPEG header marker")
        while offset < len(encoded) and encoded[offset] == 0xff:
            offset += 1
        if offset >= len(encoded):
            break
        marker = encoded[offset]
        offset += 1
        # No image dimensions are permitted to be deferred to scan data (DNL).
        if marker in {0x00, 0xd8, 0xd9, 0xda} or 0xd0 <= marker <= 0xd7:
            raise ValueError("JPEG has no valid frame header before scan")
        if marker == 0x01:  # TEM is the only standalone header marker here.
            continue
        if offset + 2 > len(encoded):
            break
        length = struct.unpack_from(">H", encoded, offset)[0]
        if length < 2 or offset + length > len(encoded):
            raise ValueError("Truncated or invalid JPEG segment")
        if marker in sof_markers:
            if length < 8:
                raise ValueError("Invalid JPEG frame header")
            height, width = struct.unpack_from(">HH", encoded, offset + 3)
            components = encoded[offset + 7]
            if not width or not height or not components or length != 8 + 3 * components:
                raise ValueError("Invalid JPEG frame dimensions/components")
            return width, height
        offset += length
    raise ValueError("Truncated JPEG header")
