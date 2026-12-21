from RobotRaconteurCompanion.Util.ImageUtil import ImageUtil
import RobotRaconteur as RR
import RobotRaconteurCompanion as RRC
import numpy as np
import pytest

# cspell: ignore rggb bggr gbrg grbg COLORMAP IMREAD IMWRITE mosaiced


@pytest.fixture
def node():
    node = RR.RobotRaconteurNode()
    node.Init()
    try:
        RRC.RegisterStdRobDefServiceTypes(node)
        yield node
    finally:
        node.Shutdown()


@pytest.fixture
def image_util(node):
    return ImageUtil(node)


def _rand(shape, dtype, rng=np.random.default_rng(1234)):
    dtype = np.dtype(dtype)
    if dtype.kind == "f":
        return (rng.random(shape) * 2000.0 - 1000.0).astype(dtype)
    info = np.iinfo(dtype)
    return rng.integers(info.min, info.max, size=shape, dtype=dtype, endpoint=True)


_RAW_CASES = [
    ("bgr888", np.uint8, 3),
    ("rgb888", np.uint8, 3),
    ("bgra8888", np.uint8, 4),
    ("rgba8888", np.uint8, 4),
    ("bgra16_16_16_16", np.uint16, 4),
    ("rgba16_16_16_16", np.uint16, 4),
    ("mono8", np.uint8, 1),
    ("mono16", np.uint16, 1),
    ("mono32", np.uint32, 1),
    ("mono_f16", np.float16, 1),
    ("mono_f32", np.float32, 1),
    ("mono_f64", np.float64, 1),
    ("bayer_rggb8888", np.uint8, 1),
    ("bayer_bggr8888", np.uint8, 1),
    ("bayer_gbrg8888", np.uint8, 1),
    ("bayer_grbg8888", np.uint8, 1),
    ("depth_u16", np.uint16, 1),
    ("depth_i16", np.int16, 1),
    ("depth_u32", np.uint32, 1),
    ("depth_i32", np.int32, 1),
    ("depth_u64", np.uint64, 1),
    ("depth_i64", np.int64, 1),
    ("depth_f32", np.float32, 1),
    ("depth_f64", np.float64, 1),
]


@pytest.mark.parametrize("encoding,dtype,channels", _RAW_CASES)
def test_image_round_trip(image_util, encoding, dtype, channels):
    shape = (10, 11) if channels == 1 else (10, 11, channels)
    arr = _rand(shape, dtype)

    rr_image = image_util.array_to_image(arr, encoding)
    info = rr_image.image_info
    assert info.width == 11
    assert info.height == 10
    assert info.step == 11 * channels * np.dtype(dtype).itemsize
    assert info.encoding == image_util._image_const["ImageEncoding"][encoding]
    assert rr_image.data.dtype == np.uint8
    assert rr_image.data.size == arr.nbytes

    # Check the wire byte order
    if encoding.startswith("rgb"):
        swapped = arr[..., [2, 1, 0]] if channels == 3 else arr[..., [2, 1, 0, 3]]
        assert np.array_equal(rr_image.data, np.ascontiguousarray(swapped).reshape(-1).view(np.uint8))
    else:
        assert np.array_equal(rr_image.data, arr.reshape(-1).view(np.uint8))

    arr2 = image_util.image_to_array(rr_image)
    assert arr2.dtype == arr.dtype
    assert arr2.shape == arr.shape
    assert np.array_equal(arr2, arr)

    # Encoding may also be passed as the enum value
    rr_image2 = image_util.array_to_image(arr, image_util._image_const["ImageEncoding"][encoding])
    assert np.array_equal(rr_image2.data, rr_image.data)


def test_image_rgb_input_not_modified(image_util):
    arr = _rand((10, 11, 3), np.uint8)
    rr_image = image_util.array_to_image(arr, "rgb888")
    data_copy = rr_image.data.copy()
    image_util.image_to_array(rr_image)
    assert np.array_equal(rr_image.data, data_copy)


@pytest.mark.parametrize("encoding,dtype", [("mono16", np.uint16), ("mono_f64", np.float64), ("bgr888", np.uint8)])
def test_image_padded_step(image_util, node, encoding, dtype):
    # Image with padded rows, like the Xiris WeldSDK widthStep
    channels = 3 if encoding == "bgr888" else 1
    shape = (10, 11) if channels == 1 else (10, 11, channels)
    expected = _rand(shape, dtype)
    itemsize = np.dtype(dtype).itemsize
    row_bytes = 11 * channels * itemsize
    step = row_bytes + 3 * itemsize

    data = np.full((10, step), 0xAB, dtype=np.uint8)
    data[:, :row_bytes] = expected.reshape(10, -1).view(np.uint8)

    rr_image = image_util._image_type()
    rr_image.image_info = image_util._image_info_type()
    rr_image.image_info.width = 11
    rr_image.image_info.height = 10
    rr_image.image_info.step = step
    rr_image.image_info.encoding = image_util._image_const["ImageEncoding"][encoding]
    rr_image.data = data.reshape(-1)

    arr = image_util.image_to_array(rr_image)
    assert arr.flags["C_CONTIGUOUS"]
    assert np.array_equal(arr, expected)


def test_image_invalid(image_util):
    arr = np.zeros((10, 11), np.uint16)
    with pytest.raises(TypeError):
        image_util.array_to_image(arr, "mono8")
    with pytest.raises(ValueError):
        image_util.array_to_image(arr, "not_an_encoding")
    with pytest.raises(ValueError):
        image_util.array_to_image(arr, "compressed")
    with pytest.raises(ValueError):
        image_util.array_to_image(np.zeros((10, 11, 3), np.uint16), "mono16")
    with pytest.raises(ValueError):
        image_util.array_to_image(np.zeros((0, 11), np.uint16), "mono16")
    with pytest.raises(TypeError):
        image_util.array_to_image([[1, 2], [3, 4]], "mono8")

    rr_image = image_util.array_to_image(arr, "mono16")
    rr_image.data = rr_image.data[:-1]
    with pytest.raises(ValueError):
        image_util.image_to_array(rr_image)

    rr_image = image_util.array_to_image(arr, "mono16")
    rr_image.image_info.step = 5
    with pytest.raises(ValueError):
        image_util.image_to_array(rr_image)

    rr_image = image_util.array_to_image(arr, "mono16")
    rr_image.data = None
    with pytest.raises(ValueError):
        image_util.image_to_array(rr_image)


def test_detect_compressed_image_format_invalid(image_util):
    assert image_util.detect_compressed_image_format(None) == ""
    assert image_util.detect_compressed_image_format(np.zeros((0,), np.uint8)) == ""
    assert image_util.detect_compressed_image_format(b"\xFF") == ""
    assert image_util.detect_compressed_image_format(np.full((100,), 0x42, np.uint8)) == ""
    assert image_util.detect_compressed_image_format(b"RIFF\x00\x00\x00\x00WAVE") == ""


def test_create_compressed_image(image_util):
    data = np.arange(10, dtype=np.uint8)
    c_img = image_util.create_compressed_image(data, 640, 480)
    assert np.array_equal(c_img.data, data)
    assert c_img.image_info.width == 640
    assert c_img.image_info.height == 480
    assert c_img.image_info.encoding == image_util._image_const["ImageEncoding"]["compressed"]

    c_img2 = image_util.create_compressed_image(b"\xFF\xD8\xFF\x00", 640, 480)
    assert image_util.detect_compressed_image_format(c_img2) == ".jpg"

    with pytest.raises(ValueError):
        image_util.create_compressed_image(np.zeros((0,), np.uint8), 640, 480)
    with pytest.raises(ValueError):
        image_util.create_compressed_image(data, 0, 480)


def test_array_to_display(image_util):
    arr = np.array([[100, 200, 300, 1000]], dtype=np.uint16)
    disp = image_util.array_to_display(arr, 100, 300)
    assert disp.dtype == np.uint8
    assert disp[0, 0] == 0
    assert abs(int(disp[0, 1]) - 128) <= 1
    assert disp[0, 2] == 255
    assert disp[0, 3] == 255  # clamped

    disp_auto = image_util.array_to_display(arr)
    assert disp_auto[0, 0] == 0
    assert disp_auto[0, 3] == 255

    f = np.array([[10.0, np.nan, 20.0, np.inf]], dtype=np.float32)
    disp_f = image_util.array_to_display(f)
    assert disp_f.tolist() == [[0, 0, 255, 0]]

    arr8 = np.full((5, 6), 42, np.uint8)
    assert np.array_equal(image_util.array_to_display(arr8), arr8)

    with pytest.raises(ValueError):
        image_util.array_to_display(arr, 300, 100)
    with pytest.raises(ValueError):
        image_util.array_to_display(arr, 100)
    with pytest.raises(ValueError):
        image_util.array_to_display(np.zeros((4, 4, 3), np.uint16), colormap=2)


def test_compressed_format_support(image_util):
    assert image_util.is_compressed_image_format_supported("*.JPEG", np.zeros((4, 4, 3), np.uint8))
    assert image_util.is_compressed_image_format_supported("tif", np.zeros((4, 4), np.float32))
    assert not image_util.is_compressed_image_format_supported(".jpg", np.zeros((4, 4), np.uint16))
    assert not image_util.is_compressed_image_format_supported(".png", np.zeros((4, 4), np.float32))
    assert not image_util.is_compressed_image_format_supported(".xyz", np.zeros((4, 4), np.uint8))
    assert image_util.get_lossless_compressed_image_format(np.zeros((4, 4), np.uint16)) == ".png"
    assert image_util.get_lossless_compressed_image_format(np.zeros((4, 4), np.float32)) == ".tiff"
    with pytest.raises(ValueError):
        image_util.get_lossless_compressed_image_format(np.zeros((4, 4), np.uint32))


# Tests below require OpenCV


def _codec_available(cv2, ext, arr):
    try:
        res, buf = cv2.imencode(ext, arr)
        return bool(res) and buf is not None and buf.size > 0
    except cv2.error:
        return False


@pytest.mark.parametrize("encoding,dtype,channels,ext", [
    ("mono16", np.uint16, 1, ".png"),
    ("bgr888", np.uint8, 3, ".png"),
    ("bgra16_16_16_16", np.uint16, 4, ".png"),
    ("mono_f32", np.float32, 1, ".tiff"),
    ("mono_f64", np.float64, 1, ".tiff"),
    ("depth_i16", np.int16, 1, ".tiff"),
    ("depth_i32", np.int32, 1, ".tiff"),
])
def test_compressed_lossless(image_util, node, encoding, dtype, channels, ext):
    cv2 = pytest.importorskip("cv2")
    shape = (10, 11) if channels == 1 else (10, 11, channels)
    arr = _rand(shape, dtype)
    if not image_util.is_compressed_image_format_supported(ext, arr):
        # Older OpenCV versions cannot store some types losslessly, and must raise instead of corrupting the data
        with pytest.raises(ValueError):
            image_util.array_to_compressed_image_lossless(arr)
        with pytest.raises(ValueError):
            image_util.array_to_compressed_image(arr, ext)
        return
    if not _codec_available(cv2, ext, arr):
        pytest.skip(f"OpenCV cannot encode {ext}")

    rr_image = image_util.array_to_image(arr, encoding)
    header_type = node.GetStructureType("com.robotraconteur.sensordata.SensorDataHeader")
    rr_image.image_info.data_header = header_type()
    rr_image.image_info.data_header.seqno = 1234

    c_img = image_util.image_to_compressed_image_lossless(rr_image)
    assert image_util.detect_compressed_image_format(c_img) == ext
    assert c_img.image_info.encoding == image_util._image_const["ImageEncoding"]["compressed"]
    assert c_img.image_info.width == 11
    assert c_img.image_info.height == 10
    assert c_img.image_info.data_header.seqno == 1234

    arr2 = image_util.compressed_image_to_array(c_img)
    assert arr2.dtype == arr.dtype
    assert np.array_equal(arr2, arr)

    rr_image2 = image_util.compressed_image_to_image(c_img)
    assert rr_image2.image_info.encoding == image_util._image_const["ImageEncoding"][encoding]
    assert rr_image2.image_info.data_header.seqno == 1234
    assert np.array_equal(image_util.image_to_array(rr_image2), arr)


def test_compressed_jpg_png(image_util):
    cv2 = pytest.importorskip("cv2")
    arr = _rand((10, 11, 3), np.uint8)

    c_jpg = image_util.array_to_compressed_image_jpg(arr, 80)
    assert image_util.detect_compressed_image_format(c_jpg) == ".jpg"
    assert image_util.compressed_image_to_array(c_jpg).shape == arr.shape

    c_png = image_util.array_to_compressed_image_png(arr)
    assert np.array_equal(image_util.compressed_image_to_array(c_png), arr)

    # rgb888 images are swapped to BGR before compression
    rr_rgb = image_util.array_to_image(arr, "rgb888")
    c_rgb = image_util.image_to_compressed_image(rr_rgb, ".png")
    assert np.array_equal(image_util.compressed_image_to_array(c_rgb), arr)

    gray = image_util.compressed_image_to_array(c_png, cv2.IMREAD_GRAYSCALE)
    assert gray.shape == (10, 11)
    gray_img = image_util.compressed_image_to_image(c_png, cv2.IMREAD_GRAYSCALE)
    assert gray_img.image_info.encoding == image_util._image_const["ImageEncoding"]["mono8"]


def test_compressed_invalid(image_util):
    pytest.importorskip("cv2")
    with pytest.raises(ValueError):
        image_util.array_to_compressed_image_jpg(np.zeros((10, 11), np.uint16))
    with pytest.raises(ValueError):
        image_util.array_to_compressed_image_jpg(np.zeros((10, 11, 4), np.uint8))
    with pytest.raises(ValueError):
        image_util.array_to_compressed_image_png(np.zeros((10, 11), np.float32))
    with pytest.raises(ValueError):
        image_util.array_to_compressed_image(np.zeros((10, 11, 3), np.uint8), ".xyz")
    with pytest.raises(ValueError):
        image_util.array_to_compressed_image(np.zeros((0, 11), np.uint8), ".png")
    with pytest.raises(ValueError):
        image_util.array_to_compressed_image_lossless(np.zeros((10, 11, 3), np.float32))

    c_img = image_util.create_compressed_image(np.full((20,), 0x42, np.uint8), 10, 11)
    with pytest.raises(ValueError):
        image_util.compressed_image_to_array(c_img)
    c_img.data = None
    with pytest.raises(ValueError):
        image_util.compressed_image_to_array(c_img)


def test_detect_compressed_image_format(image_util):
    cv2 = pytest.importorskip("cv2")
    arr = _rand((10, 11, 3), np.uint8)
    for ext in [".jpg", ".png", ".bmp", ".tiff", ".webp", ".jp2", ".ppm"]:
        if not _codec_available(cv2, ext, arr):
            continue
        c_img = image_util.array_to_compressed_image(arr, ext)
        assert image_util.detect_compressed_image_format(c_img) == ext
        assert image_util.detect_compressed_image_format(c_img.data) == ext

    f = np.full((10, 11), 1.5, np.float32)
    for ext in [".pfm", ".exr"]:
        if not _codec_available(cv2, ext, f):
            continue
        c_img = image_util.array_to_compressed_image(f, ext)
        assert image_util.detect_compressed_image_format(c_img) == ext


def test_bayer_to_bgr(image_util):
    pytest.importorskip("cv2")
    # Uniform color mosaiced with each pattern, then debayered
    b, g, r = 10, 100, 200
    patterns = {
        "bayer_rggb8888": [[r, g], [g, b]],
        "bayer_bggr8888": [[b, g], [g, r]],
        "bayer_gbrg8888": [[g, b], [r, g]],
        "bayer_grbg8888": [[g, r], [b, g]],
    }
    for encoding, p in patterns.items():
        raw = np.tile(np.array(p, np.uint8), (10, 11))
        bgr = image_util.bayer_to_bgr(raw, encoding)
        assert bgr.shape == (20, 22, 3)
        assert np.all(np.abs(bgr[10, 11].astype(int) - [b, g, r]) <= 2)

    with pytest.raises(ValueError):
        image_util.bayer_to_bgr(np.zeros((4, 4), np.uint8), "mono8")


def test_array_to_display_colormap(image_util):
    cv2 = pytest.importorskip("cv2")
    arr = np.array([[100, 200, 300, 1000]], dtype=np.uint16)
    disp = image_util.array_to_display(arr, 100, 300, cv2.COLORMAP_JET)
    assert disp.shape == (1, 4, 3)
    assert disp.dtype == np.uint8
    # Display arrays can be JPEG compressed
    image_util.array_to_compressed_image_jpg(image_util.array_to_display(arr, 100, 300))
