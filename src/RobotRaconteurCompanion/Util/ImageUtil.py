"""
Utility class to convert between Robot Raconteur Image structures and OpenCV format images. The OpenCV format
images are typically numpy arrays in monochrom, BGR, or BGRA format.

:param node: (optional) The Robot Raconteur node to use for parsing. Defaults to RobotRaconteurNode.s
:type node: RobotRaconteur.RobotRaconteurNode
:param client_obj: (optional) The client object to use for finding types. Defaults to None
:type client_obj: RobotRaconteur.ClientObject
"""

import RobotRaconteur as RR
RRN = RR.RobotRaconteurNode.s
import numpy as np

import sys

try:
    import cv2
except:
    cv2 = None

# Raw image encodings: encoding name -> (numpy dtype, channels, rgb channel order)
# Images with rgb channel order are converted to and from BGR(A) order arrays, matching OpenCV
_RAW_ENCODINGS = {
    "rgb888": (np.uint8, 3, True),
    "rgba8888": (np.uint8, 4, True),
    "bgr888": (np.uint8, 3, False),
    "bgra8888": (np.uint8, 4, False),
    "rgba16_16_16_16": (np.uint16, 4, True),
    "bgra16_16_16_16": (np.uint16, 4, False),
    "mono8": (np.uint8, 1, False),
    "mono16": (np.uint16, 1, False),
    "mono32": (np.uint32, 1, False),
    "mono_f16": (np.float16, 1, False),
    "mono_f32": (np.float32, 1, False),
    "mono_f64": (np.float64, 1, False),
    "bayer_rggb8888": (np.uint8, 1, False),
    "bayer_bggr8888": (np.uint8, 1, False),
    "bayer_gbrg8888": (np.uint8, 1, False),
    "bayer_grbg8888": (np.uint8, 1, False),
    "depth_u16": (np.uint16, 1, False),
    "depth_i16": (np.int16, 1, False),
    "depth_u32": (np.uint32, 1, False),
    "depth_i32": (np.int32, 1, False),
    "depth_u64": (np.uint64, 1, False),
    "depth_i64": (np.int64, 1, False),
    "depth_f32": (np.float32, 1, False),
    "depth_f64": (np.float64, 1, False),
}

# Default encoding for decoded arrays: (dtype, channels) -> encoding name
_ARRAY_ENCODINGS = {
    (np.dtype(np.uint8), 1): "mono8",
    (np.dtype(np.uint8), 3): "bgr888",
    (np.dtype(np.uint8), 4): "bgra8888",
    (np.dtype(np.uint16), 1): "mono16",
    (np.dtype(np.uint16), 4): "bgra16_16_16_16",
    (np.dtype(np.int16), 1): "depth_i16",
    (np.dtype(np.int32), 1): "depth_i32",
    (np.dtype(np.float16), 1): "mono_f16",
    (np.dtype(np.float32), 1): "mono_f32",
    (np.dtype(np.float64), 1): "mono_f64",
}

# Compressed formats: extension -> {dtype: allowed channel counts}
# cv2.imencode silently converts data a format cannot store, for example saturating 16-bit or floating point data
# to 8 bits for JPEG. Only these combinations are allowed.
_U8 = np.dtype(np.uint8)
_U16 = np.dtype(np.uint16)
_COMPRESSED_FORMATS = {
    ".jpg": {_U8: (1, 3)},
    ".png": {_U8: (1, 3, 4), _U16: (1, 3, 4)},
    ".webp": {_U8: (3, 4)},
    ".bmp": {_U8: (1, 3)},
    ".tiff": {_U8: (1, 3, 4), _U16: (1, 3, 4), np.dtype(np.int16): (1,), np.dtype(np.int32): (1,),
              np.dtype(np.float32): (1,), np.dtype(np.float64): (1,)},
    ".jp2": {_U8: (1, 3), _U16: (1, 3)},
    ".pgm": {_U8: (1,), _U16: (1,)},
    ".ppm": {_U8: (3,), _U16: (3,)},
    ".pfm": {np.dtype(np.float32): (1, 3)},
    ".exr": {np.dtype(np.float32): (1, 3, 4)},
}

_EXTENSION_ALIASES = {
    "jpeg": ".jpg",
    "jpe": ".jpg",
    "tif": ".tiff",
    "dib": ".bmp",
    "j2k": ".jp2",
}

# Magic bytes: (offset, bytes) checks that must all match -> extension
_MAGIC = [
    ([(0, b"\xFF\xD8\xFF")], ".jpg"),
    ([(0, b"\x89PNG\r\n\x1A\n")], ".png"),
    ([(0, b"II*\x00")], ".tiff"),
    ([(0, b"MM\x00*")], ".tiff"),
    ([(0, b"RIFF"), (8, b"WEBP")], ".webp"),
    ([(0, b"\x00\x00\x00\x0CjP  \r\n\x87\n")], ".jp2"),
    ([(0, b"\xFF\x4F\xFF\x51")], ".jp2"),
    ([(0, b"v/1\x01")], ".exr"),
    ([(0, b"PF")], ".pfm"),
    ([(0, b"Pf")], ".pfm"),
    ([(0, b"P5")], ".pgm"),
    ([(0, b"P2")], ".pgm"),
    ([(0, b"P6")], ".ppm"),
    ([(0, b"P3")], ".ppm"),
    # BMP magic is short, so also require the reserved header fields to be zero
    ([(0, b"BM"), (6, b"\x00\x00\x00\x00")], ".bmp"),
]


def _cv2_version():
    if cv2 is None:
        return None
    try:
        return tuple(int(v) for v in cv2.__version__.split(".")[:2])
    except (AttributeError, ValueError):
        return None


# Older OpenCV TIFF encoders convert these types to 8 bits: (extension, dtype) -> minimum OpenCV version
_COMPRESSED_FORMAT_MIN_CV2 = {
    (".tiff", np.dtype(np.float64)): (4, 0),
    (".tiff", np.dtype(np.int16)): (4, 6),
    (".tiff", np.dtype(np.int32)): (4, 6),
}


def _normalize_extension(ext):
    e = str(ext)
    dot = e.rfind(".")
    if dot >= 0:
        e = e[dot + 1:]
    e = e.lower()
    if not e:
        return ""
    return _EXTENSION_ALIASES.get(e, "." + e)


def _require_cv2():
    if cv2 is None:
        raise RuntimeError("OpenCV (cv2) is required for image compression")


def _check_little_endian():
    if sys.byteorder != "little":
        raise RuntimeError("Big endian platforms are not supported")


def _array_channels(arr):
    if arr.ndim == 2:
        return 1
    if arr.ndim == 3:
        return arr.shape[2]
    raise ValueError(f"Image array must have 2 or 3 dimensions, not {arr.ndim}")


class ImageUtil(object):

    def __init__(self, node=None, client_obj=None):
        if node is None:
            self._node = RRN
        else:
            self._node = node
        self._client_obj = client_obj

        self._image_type = self._node.GetStructureType("com.robotraconteur.image.Image", self._client_obj)
        self._image_info_type = self._node.GetStructureType("com.robotraconteur.image.ImageInfo", self._client_obj)
        self._compressed_image_type = self._node.GetStructureType(
            "com.robotraconteur.image.CompressedImage", self._client_obj)
        self._image_const = self._node.GetConstants("com.robotraconteur.image", self._client_obj)
        self._encoding_names = {v: k for k, v in self._image_const["ImageEncoding"].items()}

    def _encoding_name(self, encoding):
        if isinstance(encoding, str):
            if encoding not in self._image_const["ImageEncoding"]:
                raise ValueError(f"Unknown image encoding: {encoding}")
            return encoding
        try:
            return self._encoding_names[int(encoding)]
        except (KeyError, TypeError, ValueError):
            raise ValueError(f"Unknown image encoding: {encoding}")

    def _raw_encoding(self, encoding):
        name = self._encoding_name(encoding)
        if name == "compressed":
            raise ValueError("Compressed images must use the compressed image functions")
        if name not in _RAW_ENCODINGS:
            raise ValueError(f"Unsupported image encoding: {name}")
        return name, _RAW_ENCODINGS[name]

    def image_to_array(self, rr_image):
        """
        Convert a Robot Raconteur Image to an array. The array will be in the format specified by the image encoding.
        The image step (row padding) is honored.

        The following image encoding codes are supported:

        - bgr888
        - rgb888 (converted to BGR)
        - bgra8888
        - rgba8888 (converted to BGRA)
        - bgra16_16_16_16
        - rgba16_16_16_16 (converted to BGRA)
        - mono8
        - mono16
        - mono32
        - mono_f16
        - mono_f32
        - mono_f64
        - bayer_rggb8888, bayer_bggr8888, bayer_gbrg8888, bayer_grbg8888 (raw, see bayer_to_bgr())
        - depth_u16
        - depth_i16
        - depth_u32
        - depth_i32
        - depth_u64
        - depth_i64
        - depth_f32
        - depth_f64

        :param rr_image: The Robot Raconteur Image to convert
        :type rr_image: com.robotraconteur.image.Image
        :return: The converted image
        :rtype: numpy.ndarray
        """

        if rr_image is None or rr_image.image_info is None:
            raise ValueError("Image and image_info must not be None")

        info = rr_image.image_info
        _, (dtype, channels, rgb) = self._raw_encoding(info.encoding)
        dtype = np.dtype(dtype)
        if dtype.itemsize > 1:
            _check_little_endian()

        width = int(info.width)
        height = int(info.height)
        if width <= 0 or height <= 0:
            raise ValueError("Invalid image dimensions")

        if rr_image.data is None:
            raise ValueError("Image data is empty")
        data = np.asarray(rr_image.data, dtype=np.uint8).reshape(-1)
        if data.size == 0:
            raise ValueError("Image data is empty")

        row_bytes = width * channels * dtype.itemsize
        step = int(info.step)
        if step == 0:
            step = row_bytes
        if step < row_bytes:
            raise ValueError("Image step is smaller than the image row size")
        if step % dtype.itemsize != 0:
            raise ValueError("Image step is not a multiple of the pixel element size")
        if data.size != step * height:
            raise ValueError("Image data size does not match expected size")

        rows = data.reshape(height, step)
        if step != row_bytes:
            rows = np.ascontiguousarray(rows[:, :row_bytes])

        arr = rows.view(dtype)
        if channels == 1:
            arr = arr.reshape(height, width)
        else:
            arr = arr.reshape(height, width, channels)

        if rgb:
            if channels == 3:
                return arr[..., [2, 1, 0]]
            return arr[..., [2, 1, 0, 3]]

        if dtype != np.uint8 and np.may_share_memory(arr, data):
            arr = arr.copy()
        return arr

    def array_to_image(self, arr, encoding):
        """
        Convert a numpy array to a Robot Raconteur Image. The array must be in the format specified by the image encoding.

        The following image encoding codes are supported:

        - bgr888
        - rgb888 (array must be BGR)
        - bgra8888
        - rgba8888 (array must be BGRA)
        - bgra16_16_16_16
        - rgba16_16_16_16 (array must be BGRA)
        - mono8
        - mono16
        - mono32
        - mono_f16
        - mono_f32
        - mono_f64
        - bayer_rggb8888, bayer_bggr8888, bayer_gbrg8888, bayer_grbg8888
        - depth_u16
        - depth_i16
        - depth_u32
        - depth_i32
        - depth_u64
        - depth_i64
        - depth_f32
        - depth_f64

        :param arr: The array to convert
        :type arr: numpy.ndarray
        :encoding: The image encoding name, or the ImageEncoding value
        :type encoding: str | int
        :return: The converted image
        :rtype: com.robotraconteur.image.Image
        """

        name, (dtype, channels, rgb) = self._raw_encoding(encoding)
        dtype = np.dtype(dtype)

        if not isinstance(arr, np.ndarray):
            raise TypeError("Image array must be a numpy.ndarray")
        if arr.size == 0:
            raise ValueError("Image array is empty")
        if arr.dtype != dtype:
            raise TypeError(f"Image encoding {name} requires dtype {dtype.name}, not {arr.dtype.name}")
        arr_channels = _array_channels(arr)
        if arr_channels != channels:
            raise ValueError(f"Image encoding {name} requires {channels} channel(s), not {arr_channels}")
        if dtype.itemsize > 1:
            _check_little_endian()

        if rgb:
            if channels == 3:
                arr = arr[..., [2, 1, 0]]
            else:
                arr = arr[..., [2, 1, 0, 3]]

        rr_image = self._image_type()
        rr_image_info = self._image_info_type()

        rr_image.image_info = rr_image_info
        rr_image_info.width = arr.shape[1]
        rr_image_info.height = arr.shape[0]
        rr_image_info.encoding = self._image_const["ImageEncoding"][name]
        rr_image_info.step = arr.shape[1] * channels * dtype.itemsize
        rr_image.data = arr.copy(order="C").reshape(-1).view(np.uint8)
        return rr_image

    def bayer_to_bgr(self, arr, encoding):
        """
        Debayer a raw Bayer pattern array to BGR using OpenCV

        :param arr: The raw uint8 Bayer array, for example from image_to_array() with a bayer_* encoding
        :type arr: numpy.ndarray
        :param encoding: The Bayer pattern encoding name or value: bayer_rggb8888, bayer_bggr8888, bayer_gbrg8888,
            or bayer_grbg8888
        :type encoding: str | int
        :return: The BGR image
        :rtype: numpy.ndarray
        """
        _require_cv2()
        name = self._encoding_name(encoding)
        # OpenCV names Bayer conversions by the second row of the pattern, so an RGGB sensor uses COLOR_BayerBG2BGR
        codes = {
            "bayer_rggb8888": cv2.COLOR_BayerBG2BGR,
            "bayer_bggr8888": cv2.COLOR_BayerRG2BGR,
            "bayer_gbrg8888": cv2.COLOR_BayerGR2BGR,
            "bayer_grbg8888": cv2.COLOR_BayerGB2BGR,
        }
        if name not in codes:
            raise ValueError(f"Encoding is not a Bayer pattern: {name}")
        if not isinstance(arr, np.ndarray) or arr.dtype != np.uint8 or _array_channels(arr) != 1:
            raise ValueError("Bayer array must be a single channel uint8 numpy.ndarray")
        return cv2.cvtColor(arr.reshape(arr.shape[0], arr.shape[1]), codes[name])

    def is_compressed_image_format_supported(self, ext, arr):
        """
        Check if a compressed image format can store an array without corrupting it. cv2.imencode silently converts
        data it cannot store, for example saturating 16-bit or floating point data to 8 bits for JPEG.

        Supported formats and array types:

        - .jpg: uint8 with 1 or 3 channels (lossy)
        - .png: uint8 or uint16 with 1, 3, or 4 channels
        - .webp: uint8 with 3 or 4 channels
        - .bmp: uint8 with 1 or 3 channels
        - .tiff: uint8 or uint16 with 1, 3, or 4 channels, or float32, float64 (OpenCV 4 or newer), or int16 and
          int32 (OpenCV 4.6 or newer) with 1 channel
        - .jp2: uint8 or uint16 with 1 or 3 channels
        - .pgm: uint8 or uint16 with 1 channel
        - .ppm: uint8 or uint16 with 3 channels
        - .pfm: float32 with 1 or 3 channels
        - .exr: float32 with 1, 3, or 4 channels

        Other formats are not supported. This function does not check if the OpenCV build includes the encoder.

        :param ext: The file extension for the format, for example ".jpg" or ".png"
        :type ext: str
        :param arr: The array
        :type arr: numpy.ndarray
        :return: True if the format can store the array
        :rtype: bool
        """
        ext = _normalize_extension(ext)
        fmt = _COMPRESSED_FORMATS.get(ext)
        if fmt is None or not isinstance(arr, np.ndarray) or arr.ndim not in (2, 3):
            return False
        min_version = _COMPRESSED_FORMAT_MIN_CV2.get((ext, arr.dtype))
        if min_version is not None:
            version = _cv2_version()
            if version is None or version < min_version:
                return False
        return _array_channels(arr) in fmt.get(arr.dtype, ())

    def get_lossless_compressed_image_format(self, arr):
        """
        Get a lossless compressed image format for an array. Returns ".png" for uint8 and uint16 arrays with 1, 3,
        or 4 channels, and ".tiff" for single channel int16, int32, float32, and float64 arrays. Older OpenCV versions
        cannot store some of these types losslessly, see is_compressed_image_format_supported().

        :param arr: The array
        :type arr: numpy.ndarray
        :return: The file extension of the lossless format
        :rtype: str
        """
        for ext in (".png", ".tiff"):
            if self.is_compressed_image_format_supported(ext, arr):
                return ext
        raise ValueError("No lossless compressed image format available for array type")

    def _new_compressed_image(self, data, width, height):
        rr_image = self._compressed_image_type()
        rr_image_info = self._image_info_type()

        rr_image.image_info = rr_image_info
        rr_image_info.width = int(width)
        rr_image_info.height = int(height)
        rr_image_info.step = 0
        rr_image_info.encoding = self._image_const["ImageEncoding"]["compressed"]
        rr_image.data = data
        return rr_image

    def array_to_compressed_image(self, arr, ext, params=None):
        """
        Convert a numpy array to a compressed Robot Raconteur Image using cv2.imencode. The format must be able to
        store the array type, see is_compressed_image_format_supported().

        :param arr: The array to convert
        :type arr: numpy.ndarray
        :param ext: The file extension for the format, for example ".jpg" or ".png"
        :type ext: str
        :param params: (optional) Parameters for cv2.imencode
        :type params: list[int]
        :return: The converted image
        :rtype: com.robotraconteur.image.CompressedImage
        """
        _require_cv2()
        if not isinstance(arr, np.ndarray):
            raise TypeError("Image array must be a numpy.ndarray")
        if arr.size == 0:
            raise ValueError("Image array is empty")
        if not self.is_compressed_image_format_supported(ext, arr):
            raise ValueError(f"Compressed image format \"{ext}\" is not supported or cannot store "
                             f"{arr.dtype.name} arrays with {_array_channels(arr)} channel(s)")

        res, encimg = cv2.imencode(_normalize_extension(ext), arr, [] if params is None else list(params))
        if not res or encimg is None or encimg.size == 0:
            raise ValueError("Image compression failed")

        return self._new_compressed_image(encimg.reshape(-1), arr.shape[1], arr.shape[0])

    def array_to_compressed_image_lossless(self, arr):
        """
        Convert a numpy array to a compressed Robot Raconteur Image using a lossless format. The format is selected
        using get_lossless_compressed_image_format().

        :param arr: The array to convert
        :type arr: numpy.ndarray
        :return: The converted image
        :rtype: com.robotraconteur.image.CompressedImage
        """
        if not isinstance(arr, np.ndarray):
            raise TypeError("Image array must be a numpy.ndarray")
        return self.array_to_compressed_image(arr, self.get_lossless_compressed_image_format(arr))

    def array_to_compressed_image_jpg(self, arr, quality=95):
        """
        Convert a numpy array to a compressed Robot Raconteur Image in jpg format. The array must be uint8 with
        1 or 3 channels. Use array_to_display() to convert other arrays first.

        :param arr: The array to convert
        :type arr: numpy.ndarray
        :param quality: The JPEG quality (0-100). Default is 95.
        :type quality: int
        :return: The converted image
        :rtype: com.robotraconteur.image.CompressedImage
        """
        _require_cv2()
        return self.array_to_compressed_image(arr, ".jpg", [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])

    def array_to_compressed_image_png(self, arr):
        """
        Convert a numpy array to a compressed Robot Raconteur Image in png format. The array must be uint8 or uint16
        with 1, 3, or 4 channels.

        :param arr: The array to convert
        :type arr: numpy.ndarray
        :return: The converted image
        :rtype: com.robotraconteur.image.CompressedImage
        """
        return self.array_to_compressed_image(arr, ".png")

    def image_to_compressed_image(self, rr_image, ext, params=None):
        """
        Convert a Robot Raconteur Image to a compressed Robot Raconteur Image. The data_header is copied.

        :param rr_image: The image to compress
        :type rr_image: com.robotraconteur.image.Image
        :param ext: The file extension for the format, for example ".jpg" or ".png"
        :type ext: str
        :param params: (optional) Parameters for cv2.imencode
        :type params: list[int]
        :return: The compressed image
        :rtype: com.robotraconteur.image.CompressedImage
        """
        ret = self.array_to_compressed_image(self.image_to_array(rr_image), ext, params)
        ret.image_info.data_header = rr_image.image_info.data_header
        return ret

    def image_to_compressed_image_lossless(self, rr_image):
        """
        Convert a Robot Raconteur Image to a compressed Robot Raconteur Image using a lossless format. Color images and
        8 and 16-bit monochrome images use PNG, and signed integer and floating point images use TIFF. The data_header
        is copied.

        :param rr_image: The image to compress
        :type rr_image: com.robotraconteur.image.Image
        :return: The compressed image
        :rtype: com.robotraconteur.image.CompressedImage
        """
        ret = self.array_to_compressed_image_lossless(self.image_to_array(rr_image))
        ret.image_info.data_header = rr_image.image_info.data_header
        return ret

    def compressed_image_to_array(self, rr_compressed_image, flags=-1):
        """
        Convert a compressed Robot Raconteur Image to a numpy array. This function uses cv2.imdecode to decode the image.

        :param rr_compressed_image: The image to convert
        :type rr_compressed_image: com.robotraconteur.image.CompressedImage
        :param flags: OpenCV flags for decoding. Default is -1.
        :type flags: int
        """
        _require_cv2()
        if rr_compressed_image is None or rr_compressed_image.data is None or len(rr_compressed_image.data) == 0:
            raise ValueError("CompressedImage data is empty")
        arr = cv2.imdecode(np.asarray(rr_compressed_image.data, dtype=np.uint8), flags)
        if arr is None:
            raise ValueError("Failed to decode CompressedImage data")
        return arr

    def compressed_image_to_image(self, rr_compressed_image, flags=-1):
        """
        Convert a compressed Robot Raconteur Image to a Robot Raconteur Image. The encoding is selected from the
        decoded array type: mono8, bgr888, bgra8888, mono16, bgra16_16_16_16, depth_i16, depth_i32, mono_f16,
        mono_f32, or mono_f64. The data_header is copied.

        :param rr_compressed_image: The image to convert
        :type rr_compressed_image: com.robotraconteur.image.CompressedImage
        :param flags: OpenCV flags for decoding. Default is -1.
        :type flags: int
        :return: The decompressed image
        :rtype: com.robotraconteur.image.Image
        """
        arr = self.compressed_image_to_array(rr_compressed_image, flags)
        encoding = _ARRAY_ENCODINGS.get((arr.dtype, _array_channels(arr)))
        if encoding is None:
            raise ValueError(f"No image encoding for decoded {arr.dtype.name} array with "
                             f"{_array_channels(arr)} channel(s)")
        ret = self.array_to_image(arr, encoding)
        if rr_compressed_image.image_info is not None:
            ret.image_info.data_header = rr_compressed_image.image_info.data_header
        return ret

    def detect_compressed_image_format(self, data):
        """
        Detect the format of compressed image data from its magic bytes. The CompressedImage structure does not store
        the format. Does not require OpenCV.

        :param data: The compressed image data, or a CompressedImage
        :type data: numpy.ndarray | bytes | com.robotraconteur.image.CompressedImage
        :return: The file extension of the format: ".jpg", ".png", ".tiff", ".webp", ".jp2", ".exr", ".pfm", ".pgm",
            ".ppm", or ".bmp". An empty string is returned if the format is not recognized.
        :rtype: str
        """
        if hasattr(data, "image_info"):
            data = data.data
        if data is None:
            return ""
        if isinstance(data, (bytes, bytearray)):
            header = bytes(data[:16])
        else:
            header = bytes(np.asarray(data, dtype=np.uint8).reshape(-1)[:16])
        for checks, ext in _MAGIC:
            if all(header[offset:offset + len(magic)] == magic for offset, magic in checks):
                return ext
        return ""

    def create_compressed_image(self, data, width, height):
        """
        Create a compressed Robot Raconteur Image from data that is already encoded, such as MJPEG camera frames or
        the contents of an image file, without decoding it.

        :param data: The encoded image data
        :type data: numpy.ndarray | bytes
        :param width: The image width in pixels
        :type width: int
        :param height: The image height in pixels
        :type height: int
        :return: The compressed image
        :rtype: com.robotraconteur.image.CompressedImage
        """
        if data is None:
            raise ValueError("CompressedImage data is empty")
        if isinstance(data, (bytes, bytearray)):
            data = np.frombuffer(data, dtype=np.uint8).copy()
        data = np.asarray(data, dtype=np.uint8).reshape(-1)
        if data.size == 0:
            raise ValueError("CompressedImage data is empty")
        if int(width) <= 0 or int(height) <= 0:
            raise ValueError("Invalid image dimensions")
        return self._new_compressed_image(data, width, height)

    def array_to_display(self, arr, min_val=None, max_val=None, colormap=None):
        """
        Convert an array to a uint8 array for display. The array is linearly scaled so that min_val maps to 0 and
        max_val maps to 255. Values outside the range are clamped. Non-finite values (NaN and infinity) map to 0. This
        is useful to display or JPEG compress high bit depth images, such as thermal or depth images.

        If min_val and max_val are None or equal, the range is taken from the minimum and maximum finite values in
        the array, except that uint8 arrays are returned unchanged.

        If colormap is not None, cv2.applyColorMap is used to convert the result to a BGR image, for example
        with cv2.COLORMAP_JET. A colormap can only be applied to a single channel array.

        :param arr: The array to convert
        :type arr: numpy.ndarray
        :param min_val: (optional) The value that maps to 0
        :type min_val: float
        :param max_val: (optional) The value that maps to 255
        :type max_val: float
        :param colormap: (optional) The OpenCV colormap
        :type colormap: int
        :return: The uint8 array
        :rtype: numpy.ndarray
        """
        if not isinstance(arr, np.ndarray):
            raise TypeError("Image array must be a numpy.ndarray")
        if arr.size == 0:
            raise ValueError("Image array is empty")
        channels = _array_channels(arr)
        if colormap is not None and channels != 1:
            raise ValueError("Colormap can only be applied to a single channel array")
        if (min_val is None) != (max_val is None):
            raise ValueError("min_val and max_val must both be specified, or both be None")
        if min_val is not None and min_val > max_val:
            raise ValueError("min_val must not be greater than max_val")

        auto_range = min_val is None or min_val == max_val

        if arr.dtype == np.uint8 and auto_range:
            out = arr.copy()
        else:
            d = arr.astype(np.float64)
            valid = np.isfinite(d)
            if auto_range:
                if np.any(valid):
                    min_val = float(np.min(d[valid]))
                    max_val = float(np.max(d[valid]))
                else:
                    min_val = 0.0
                    max_val = 0.0
            scale = 255.0 / (max_val - min_val) if max_val > min_val else 0.0
            d = np.where(valid, d, min_val)
            # Same arithmetic and rounding (half to even) as OpenCV convertTo, so the C++ and Python results match
            out = np.clip(np.rint(d * scale + (-min_val * scale)), 0, 255).astype(np.uint8)
            out[~valid] = 0

        if colormap is not None:
            _require_cv2()
            return cv2.applyColorMap(out.reshape(out.shape[0], out.shape[1]), int(colormap))
        return out
