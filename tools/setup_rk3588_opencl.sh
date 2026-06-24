#!/usr/bin/env bash
set -euo pipefail

container="${1:-wheeltec_noetic}"

if [[ ! -e /dev/mali0 ]]; then
    echo "ERROR: /dev/mali0 is not available on the RK3588 host." >&2
    exit 1
fi

driver=""
for candidate in \
    /usr/lib/aarch64-linux-gnu/mali/libmali.so.1.9.0 \
    /usr/lib/aarch64-linux-gnu/mali/libmali.so.1
do
    if [[ -e "$candidate" ]]; then
        driver="$(readlink -f "$candidate")"
        break
    fi
done

if [[ -z "$driver" ]]; then
    echo "ERROR: Mali userspace driver was not found on the host." >&2
    exit 1
fi

docker inspect "$container" >/dev/null
docker exec "$container" mkdir -p /opt/mali-opencl /etc/OpenCL/vendors
docker cp "$driver" "$container":/opt/mali-opencl/libmali.so.1.9.0
docker exec "$container" bash -lc '
    set -e
    ln -sfn libmali.so.1.9.0 /opt/mali-opencl/libMaliOpenCL.so.1
    printf "%s\n" /opt/mali-opencl/libMaliOpenCL.so.1 \
        > /etc/OpenCL/vendors/mali.icd
    chmod 0644 \
        /opt/mali-opencl/libmali.so.1.9.0 \
        /etc/OpenCL/vendors/mali.icd
'

docker exec -i "$container" python3 - <<'PY'
import ctypes
from ctypes import byref, c_uint, c_void_p

opencl = ctypes.CDLL("libOpenCL.so.1")
opencl.clGetPlatformIDs.argtypes = [
    c_uint,
    ctypes.POINTER(c_void_p),
    ctypes.POINTER(c_uint),
]
opencl.clGetPlatformIDs.restype = ctypes.c_int

count = c_uint()
result = opencl.clGetPlatformIDs(0, None, byref(count))
if result != 0 or count.value == 0:
    raise SystemExit(
        f"OpenCL enumeration failed: result={result}, platforms={count.value}"
    )

print(f"OpenCL runtime ready: {count.value} platform(s)")
PY

echo "Mali OpenCL runtime installed in container: $container"
echo "Build packages, if missing:"
echo "  apt-get install ocl-icd-opencl-dev opencl-headers"
