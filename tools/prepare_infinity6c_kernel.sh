#!/usr/bin/env bash
set -euo pipefail

# Materialize and prepare the exact public kernel tree used by the PW203 warm
# sensor provider. Generated files remain outside the source repository.

readonly KERNEL_URL="https://github.com/OpenIPC/linux.git"
readonly KERNEL_BRANCH="sigmastar-infinity6c"
readonly KERNEL_COMMIT="d17f67f1f90259dab41b6b6abb28fb64348d83e9"
readonly KERNEL_DEFCONFIG="infinity6c_ssc027d_s01a_spinand_usbcam_defconfig"
readonly CROSS_COMPILE="arm-linux-gnueabihf-"

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repository="$(cd -- "$script_dir/.." && pwd)"
fragment="$repository/sensor-provider/kernel-config.fragment"
script_path="$script_dir/prepare_infinity6c_kernel.sh"

if [[ -n "${PODBAY_BUILD_ROOT:-}" ]]; then
    build_root="$PODBAY_BUILD_ROOT"
elif [[ -d /mnt/bulk_data && -w /mnt/bulk_data ]]; then
    build_root="/mnt/bulk_data/podbay-build"
else
    build_root="${XDG_CACHE_HOME:-$HOME/.cache}/podbay-camera-firmware/build"
fi

kernel_build="${PODBAY_KERNEL_BUILD:-$build_root/infinity6c-linux}"
jobs="${PODBAY_BUILD_JOBS:-4}"

if [[ "${1:-}" == "--print-pins" ]]; then
    printf 'url=%s\nbranch=%s\ncommit=%s\ndefconfig=%s\n' \
        "$KERNEL_URL" "$KERNEL_BRANCH" "$KERNEL_COMMIT" "$KERNEL_DEFCONFIG"
    exit 0
fi
if [[ $# -ne 0 ]]; then
    printf 'usage: %s [--print-pins]\n' "$0" >&2
    exit 2
fi
if [[ ! "$jobs" =~ ^[1-9][0-9]*$ ]]; then
    printf 'PODBAY_BUILD_JOBS must be a positive integer, got %q\n' "$jobs" >&2
    exit 2
fi

for program in git make sha256sum "${CROSS_COMPILE}gcc"; do
    if ! command -v "$program" >/dev/null 2>&1; then
        printf 'required program is not installed: %s\n' "$program" >&2
        exit 1
    fi
done
if [[ ! -f "$fragment" ]]; then
    printf 'kernel configuration fragment is absent: %s\n' "$fragment" >&2
    exit 1
fi

mkdir -p -- "$build_root"
if [[ ! -e "$kernel_build" ]]; then
    stage="$(mktemp -d -- "$build_root/.infinity6c-linux.XXXXXX")"
    cleanup_stage() {
        if [[ -d "$stage" ]]; then
            rm -rf -- "$stage"
        fi
    }
    trap cleanup_stage EXIT
    printf 'cloning pinned Infinity6C kernel %s\n' "$KERNEL_COMMIT" >&2
    git init --quiet "$stage/tree"
    git -C "$stage/tree" remote add origin "$KERNEL_URL"
    git -C "$stage/tree" fetch --depth 1 --filter=blob:none origin \
        "$KERNEL_COMMIT" >&2
    git -C "$stage/tree" checkout --quiet --detach "$KERNEL_COMMIT"
    actual_commit="$(git -C "$stage/tree" rev-parse HEAD)"
    if [[ "$actual_commit" != "$KERNEL_COMMIT" ]]; then
        printf 'kernel branch moved: got %s, expected %s\n' \
            "$actual_commit" "$KERNEL_COMMIT" >&2
        exit 1
    fi
    mv -- "$stage/tree" "$kernel_build"
    rmdir -- "$stage"
    trap - EXIT
fi

if [[ ! -d "$kernel_build/.git" ]]; then
    printf 'refusing non-Git kernel build path: %s\n' "$kernel_build" >&2
    exit 1
fi
actual_commit="$(git -C "$kernel_build" rev-parse HEAD)"
if [[ "$actual_commit" != "$KERNEL_COMMIT" ]]; then
    printf 'refusing kernel tree at %s: got commit %s, expected %s\n' \
        "$kernel_build" "$actual_commit" "$KERNEL_COMMIT" >&2
    exit 1
fi
tracked_changes="$(git -C "$kernel_build" diff --name-only --ignore-submodules --)"
if [[ -n "$tracked_changes" && \
      "$tracked_changes" != "drivers/sstar/include/ms_version.h" ]] || \
   ! git -C "$kernel_build" diff --cached --quiet --ignore-submodules --; then
    printf 'refusing a kernel tree with tracked source changes: %s\n' \
        "$kernel_build" >&2
    exit 1
fi

defconfig="$kernel_build/arch/arm/configs/$KERNEL_DEFCONFIG"
if [[ ! -f "$defconfig" ]]; then
    printf 'pinned defconfig is absent: %s\n' "$defconfig" >&2
    exit 1
fi

compiler_identity="$("${CROSS_COMPILE}gcc" --version)"
preparation_key="$({
    printf 'schema=podbay-infinity6c-prepared-v1\n'
    printf 'commit=%s\n' "$KERNEL_COMMIT"
    printf 'defconfig=%s\n' "$KERNEL_DEFCONFIG"
    sha256sum -- "$defconfig" "$fragment" "$script_path"
    printf '%s\n' "$compiler_identity"
} | sha256sum | awk '{print $1}')"
marker="$build_root/.infinity6c-${KERNEL_COMMIT}.prepared"

marker_key=""
marker_config=""
marker_autoconf=""
marker_version=""
if [[ -f "$marker" ]]; then
    marker_key="$(sed -n 's/^preparation_key=//p' "$marker")"
    marker_config="$(sed -n 's/^config_sha256=//p' "$marker")"
    marker_autoconf="$(sed -n 's/^autoconf_sha256=//p' "$marker")"
    marker_version="$(sed -n 's/^ms_version_sha256=//p' "$marker")"
fi
current_config=""
current_autoconf=""
current_version=""
if [[ -f "$kernel_build/.config" ]]; then
    current_config="$(sha256sum -- "$kernel_build/.config" | awk '{print $1}')"
fi
if [[ -f "$kernel_build/include/generated/autoconf.h" ]]; then
    current_autoconf="$(sha256sum -- \
        "$kernel_build/include/generated/autoconf.h" | awk '{print $1}')"
fi
if [[ -f "$kernel_build/drivers/sstar/include/ms_version.h" ]]; then
    current_version="$(sha256sum -- \
        "$kernel_build/drivers/sstar/include/ms_version.h" | awk '{print $1}')"
fi

if [[ "$marker_key" == "$preparation_key" && \
      -n "$marker_config" && "$marker_config" == "$current_config" && \
      -n "$marker_autoconf" && "$marker_autoconf" == "$current_autoconf" && \
      -n "$marker_version" && "$marker_version" == "$current_version" ]]; then
    printf 'prepared Infinity6C kernel cache hit: %s\n' "$kernel_build" >&2
    printf '%s\n' "$kernel_build"
    exit 0
fi

printf 'preparing pinned Infinity6C module tree at %s\n' "$kernel_build" >&2
make -C "$kernel_build" ARCH=arm CROSS_COMPILE="$CROSS_COMPILE" \
    "$KERNEL_DEFCONFIG" >&2
"$kernel_build/scripts/config" --file "$kernel_build/.config" \
    --disable KALLSYMS --disable PERF_EVENTS --disable MODULES_TREE_LOOKUP
make -C "$kernel_build" ARCH=arm CROSS_COMPILE="$CROSS_COMPILE" \
    olddefconfig >&2
make -C "$kernel_build" -j"$jobs" ARCH=arm CROSS_COMPILE="$CROSS_COMPILE" \
    modules_prepare >&2

if [[ ! -f "$kernel_build/include/generated/autoconf.h" ]]; then
    printf 'kernel modules_prepare did not produce autoconf.h\n' >&2
    exit 1
fi
config_sha256="$(sha256sum -- "$kernel_build/.config" | awk '{print $1}')"
autoconf_sha256="$(sha256sum -- \
    "$kernel_build/include/generated/autoconf.h" | awk '{print $1}')"
version_sha256="$(sha256sum -- \
    "$kernel_build/drivers/sstar/include/ms_version.h" | awk '{print $1}')"
marker_stage="$(mktemp -- "$build_root/.infinity6c-marker.XXXXXX")"
printf 'preparation_key=%s\nconfig_sha256=%s\nautoconf_sha256=%s\nms_version_sha256=%s\n' \
    "$preparation_key" "$config_sha256" "$autoconf_sha256" \
    "$version_sha256" >"$marker_stage"
mv -- "$marker_stage" "$marker"

printf 'prepared Infinity6C kernel cache refreshed: %s\n' "$kernel_build" >&2
printf '%s\n' "$kernel_build"
