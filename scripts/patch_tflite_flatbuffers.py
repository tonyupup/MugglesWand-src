Import("env")

from pathlib import Path
from shutil import rmtree

libdeps = Path(env.subst("$PROJECT_LIBDEPS_DIR")) / env.subst("$PIOENV")
header = libdeps / "TensorFlowLite_ESP32" / "src/third_party/flatbuffers/stl_emulation.h"
if header.exists():
    source = header.read_text()
    patched = source.replace("  const size_type count_;", "  size_type count_;")
    patched = patched.replace(
        "    count_ = other.count_;\n  }",
        "    count_ = other.count_;\n    return *this;\n  }",
    )
    if patched != source:
        header.write_text(patched)

# The project uses TensorFlow Lite for Micro inference only. This unused
# display driver is incompatible with the ESP-IDF version bundled by Arduino
# core 3.x and is otherwise picked up by PlatformIO's recursive library scan.
screen_drivers = libdeps / "TensorFlowLite_ESP32" / "src/screen"
if screen_drivers.exists():
    rmtree(screen_drivers)

# GCC 14 rejects this class-specific private delete during placement-new
# construction. The planner lives in the TFLM arena and is never deleted.
planner = (
    libdeps
    / "TensorFlowLite_ESP32"
    / "src/tensorflow/lite/micro/memory_planner/greedy_memory_planner.h"
)
if planner.exists():
    source = planner.read_text()
    source = source.replace("  TF_LITE_REMOVE_VIRTUAL_DELETE\n", "")
    planner.write_text(source)

# Apply the same placement-new compatibility fix to the other TFLM arena
# objects that use this macro before placement construction under GCC 14.
micro = libdeps / "TensorFlowLite_ESP32" / "src/tensorflow/lite/micro"
if micro.exists():
    for header in micro.rglob("*.h"):
        source = header.read_text()
        patched = source.replace("  TF_LITE_REMOVE_VIRTUAL_DELETE\n", "")
        if patched != source:
            header.write_text(patched)
