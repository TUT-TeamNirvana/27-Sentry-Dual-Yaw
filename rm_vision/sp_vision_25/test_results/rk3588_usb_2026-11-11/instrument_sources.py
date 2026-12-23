"""Create measured decoder/capture copies; fail if baseline replacement sites differ."""
import hashlib
import json
from pathlib import Path

root = Path(__file__).resolve().parent
source = root.parent.parent / 'io' / 'usbcamera'
target = root / 'instrumented'
target.mkdir(exist_ok=True)


def replace(text, old, new):
    if text.count(old) != 1:
        raise RuntimeError(f'Expected exactly one instrumentation site: {old}')
    return text.replace(old, new)


manifest = {}
for name in ['mpp_decoder.cpp', 'decoder.cpp', 'v4l2_capture.cpp']:
    original = (source / name).read_text()
    content = '#include "bench_metrics.hpp"\n' + original
    if name == 'mpp_decoder.cpp':
        content = replace(content, 'if (!valid_jpeg) return {};', 'if (!valid_jpeg) { bench::decode.invalid=true; return {}; }')
        content = replace(content, 'if (!lease) return {};', 'if (!lease) { bench::decode.pool_empty=true; return {}; }')
        content = replace(content, 'if (!mpp_buffer_get_ptr(input_))', 'const auto bench_mpp_begin=std::chrono::steady_clock::now();\n    if (!mpp_buffer_get_ptr(input_))')
        content = replace(content, 'if (!valid) return {};', 'bench::decode.mpp_us=std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now()-bench_mpp_begin).count();\n    if (!valid) { bench::decode.invalid=true; return {}; }\n    const auto bench_rga_begin=std::chrono::steady_clock::now();')
        content = replace(content, 'lease->synced=true;', 'bench::decode.rga_us=std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now()-bench_rga_begin).count();\n    lease->synced=true;')
    elif name == 'decoder.cpp':
        content = replace(content, 'if (!slot) return {};', 'if (!slot) { bench::decode.pool_empty=true; return {}; }')
        content = replace(content, 'catch (const cv::Exception &) { return {}; }', 'catch (const cv::Exception &) { bench::decode.invalid=true; return {}; }')
        content = replace(content, 'if (image.empty()) return {};', 'if (image.empty()) { bench::decode.invalid=true; return {}; }')
    else:
        content = replace(content, 'if ((b.flags & V4L2_BUF_FLAG_ERROR) || !b.bytesused) {', 'bench::capture.flags=b.flags;\n    bench::capture.raw_timestamp_us=int64_t(b.timestamp.tv_sec)*1000000+b.timestamp.tv_usec;\n    if (b.flags & V4L2_BUF_FLAG_ERROR) ++bench::capture.error_buffers;\n    if (!b.bytesused) ++bench::capture.empty_buffers;\n    if ((b.flags & V4L2_BUF_FLAG_ERROR) || !b.bytesused) {')
    (target / name).write_text(content)
    manifest[name] = {'baseline_sha256': hashlib.sha256(original.encode()).hexdigest(),
                      'instrumented_sha256': hashlib.sha256(content.encode()).hexdigest()}
(root / 'instrumentation_manifest.json').write_text(json.dumps(manifest, indent=2))
