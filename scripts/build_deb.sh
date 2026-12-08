#!/usr/bin/env bash
set -euo pipefail

# ==============================================================================
# build_deb.sh - RISC-V (reCamera SG2002) build of armd
#
# Usage: build_deb.sh [--flavor recamera|lite] [--dry-run] [VERSION]
#
#   --flavor recamera  (default) core + kits/recamera-b601dm: the rebot-teleop
#                      deb (armd with embedded cockpit, rebot-vision, init script,
#                      Wi-Fi AP, CAN setup, URDF, gallery manifest)
#                      -> dist/rebot-teleop_<VERSION>_riscv64.deb
#                      VERSION default: kits/recamera-b601dm/packaging/debian/control
#                      rebot-vision: REBOT_VISION_BIN=<prebuilt binary>, or
#                      RECAMERA_DOCKER=<tpuc_dev container> to build it with
#                      scripts/build_vision.sh (see that script for the paths)
#                      REBOT_SDK_DIR=<rebot-companion checkout>: its rebot/ Python
#                      package goes to /usr/share/rebot-teleop/python (required)
#                      REBOT_MODELS_DIR=<cache dir>: local cache for bundled vision
#                      models from models.tsv (default: target/models-cache; missing
#                      files are fetched from the CDN via scripts/fetch_models.sh)
#   --flavor lite      core only: the armd binary with LICENSE and
#                      THIRD_PARTY_NOTICES.md, no init script, no kit files
#                      -> dist/armd-lite_<VERSION>_riscv64.tar.gz
#                      VERSION default: Cargo.toml
#   --dry-run          print the cargo build command for the selected flavor and exit 0
#   ARMD_EXTRA_FEATURES  optional comma-separated Cargo features appended to --features (default empty)
# ==============================================================================

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
PACKAGING_DIR="${REPO_ROOT}/kits/recamera-b601dm/packaging"
TARGET_TRIPLE="riscv64gc-unknown-linux-musl"

FLAVOR="recamera"
DRY_RUN=0
CUSTOM_VERSION=""
CUSTOM_TARGET_DIR=""
CUSTOM_STAGING_DIR=""
CUSTOM_OUTPUT_DEB=""
while [ $# -gt 0 ]; do
    case "$1" in
        --flavor) FLAVOR="${2:-}"; shift 2 ;;
        --flavor=*) FLAVOR="${1#--flavor=}"; shift ;;
        --target-dir) [ $# -ge 2 ] && [ -n "${2}" ] || { echo "Error: --target-dir requires a path" >&2; exit 1; }; CUSTOM_TARGET_DIR="$2"; shift 2 ;;
        --target-dir=*) CUSTOM_TARGET_DIR="${1#--target-dir=}"; shift ;;
        --staging-dir) [ $# -ge 2 ] && [ -n "${2}" ] || { echo "Error: --staging-dir requires a path" >&2; exit 1; }; CUSTOM_STAGING_DIR="$2"; shift 2 ;;
        --staging-dir=*) CUSTOM_STAGING_DIR="${1#--staging-dir=}"; shift ;;
        --output-deb) [ $# -ge 2 ] && [ -n "${2}" ] || { echo "Error: --output-deb requires a path" >&2; exit 1; }; CUSTOM_OUTPUT_DEB="$2"; shift 2 ;;
        --output-deb=*) CUSTOM_OUTPUT_DEB="${1#--output-deb=}"; shift ;;
        --dry-run) DRY_RUN=1; shift ;;
        -h|--help) sed -n '4,24p' "${BASH_SOURCE[0]}"; exit 0 ;;
        -*) echo "Error: unknown option $1" >&2; exit 1 ;;
        *) CUSTOM_VERSION="$1"; shift ;;
    esac
done
case "$FLAVOR" in
    recamera|lite) ;;
    *) echo "Error: --flavor must be recamera or lite (got '${FLAVOR}')" >&2; exit 1 ;;
esac
if [ -n "${CUSTOM_STAGING_DIR}" ] && [ "${CUSTOM_STAGING_DIR}" = "/" ]; then
    echo "Error: refusing --staging-dir=/" >&2; exit 1
fi
if [ -n "${CUSTOM_OUTPUT_DEB}" ] && [ "${FLAVOR}" != "recamera" ]; then
    echo "Error: --output-deb is only valid with --flavor recamera" >&2; exit 1
fi
# The recamera deb runs user programs that import the rebot SDK; lite has no SDK.
if [ "$DRY_RUN" -eq 0 ] && [ "$FLAVOR" = "recamera" ] && { [ -z "${REBOT_SDK_DIR:-}" ] || [ ! -d "${REBOT_SDK_DIR}/rebot" ]; }; then
    echo "Error: the recamera flavor needs the rebot Python SDK: set REBOT_SDK_DIR=<rebot-companion checkout>" >&2
    echo "       (a directory with rebot/; got '${REBOT_SDK_DIR:-}')." >&2
    exit 1
fi

# SG2002 RISC-V musl toolchain (sophgo host-tools: gcc/riscv64-linux-musl-x86_64).
# Only its T-Head (lib64v0p7_xthead/lp64d) libraries are used; rust-lld links.
# REC_TOOLCHAIN and RISCV_SYSROOT are accepted as older names.
TOOLCHAIN_ROOT="${RECAMERA_TOOLCHAIN:-${REC_TOOLCHAIN:-${RISCV_SYSROOT:-}}}"

# Target version (from CLI arg, or debian/control for recamera, or Cargo.toml)
if [ -n "$CUSTOM_VERSION" ]; then
    VERSION="$CUSTOM_VERSION"
elif [ "$FLAVOR" = "recamera" ] && [ -f "${PACKAGING_DIR}/debian/control" ]; then
    VERSION="$(grep -m1 '^Version:' "${PACKAGING_DIR}/debian/control" | awk '{print $2}')"
else
    VERSION="$(grep -m1 '^version = ' "${REPO_ROOT}/Cargo.toml" | cut -d '"' -f 2)"
fi

echo "====================================================================="
if [ "$FLAVOR" = "lite" ]; then
    echo "Building armd lite tarball v${VERSION} (${TARGET_TRIPLE})"
else
    echo "Building rebot-teleop debian package v${VERSION} (${TARGET_TRIPLE})"
fi
echo "====================================================================="

if [ "$DRY_RUN" -eq 0 ]; then
    # Check toolchain availability
    if ! command -v cargo >/dev/null 2>&1; then
        echo "Error: cargo is not installed or not in PATH" >&2
        exit 1
    fi

    if [ "$FLAVOR" = "recamera" ] && ! command -v dpkg-deb >/dev/null 2>&1; then
        echo "Error: dpkg-deb is not installed or not in PATH" >&2
        exit 1
    fi

    if [ "$FLAVOR" = "recamera" ] && [ -z "${REBOT_VISION_BIN:-}" ] && [ -z "${RECAMERA_DOCKER:-}" ]; then
        echo "Error: the recamera flavor needs rebot-vision: set RECAMERA_DOCKER=<tpuc_dev container>" >&2
        echo "       to build it (scripts/build_vision.sh), or REBOT_VISION_BIN=<prebuilt binary>." >&2
        exit 1
    fi

    # Linker flags: either RUSTFLAGS is set by the caller, or they are built from
    # RECAMERA_TOOLCHAIN. RUSTFLAGS replaces the rustflags in .cargo/config.toml,
    # so the full list is given here.
    if [ -z "${RUSTFLAGS:-}" ]; then
        if [ -z "$TOOLCHAIN_ROOT" ] || [ ! -d "$TOOLCHAIN_ROOT" ]; then
            echo "Error: set RECAMERA_TOOLCHAIN to the riscv64-linux-musl-x86_64 toolchain directory" >&2
            echo "       (from https://github.com/sophgo/host-tools, gcc/riscv64-linux-musl-x86_64)," >&2
            echo "       or set RUSTFLAGS with the linker search paths yourself." >&2
            exit 1
        fi
        GCC_LIB_DIR="$(ls -d "${TOOLCHAIN_ROOT}"/lib/gcc/riscv64-unknown-linux-musl/*/lib64v0p7_xthead/lp64d 2>/dev/null | head -n1)"
        if [ -z "$GCC_LIB_DIR" ]; then
            echo "Error: no lib/gcc/riscv64-unknown-linux-musl/<version>/lib64v0p7_xthead/lp64d under ${TOOLCHAIN_ROOT}" >&2
            exit 1
        fi
        # -enable-machine-outliner=never: see .cargo/config.toml (outliner miscompile, 1.6.3).
        export RUSTFLAGS="-C linker=rust-lld -C target-feature=+crt-static \
-C llvm-args=-enable-machine-outliner=never \
-L ${GCC_LIB_DIR} \
-L ${TOOLCHAIN_ROOT}/sysroot/lib64v0p7_xthead/lp64d \
-L ${TOOLCHAIN_ROOT}/sysroot/usr/lib64v0p7_xthead/lp64d"
    fi
fi

# 1. Compile armd binary for RISC-V musl
if [ "$FLAVOR" = "lite" ]; then echo "[1/3] Compiling armd for ${TARGET_TRIPLE} (release mode)..."; else echo "[1/5] Compiling armd for ${TARGET_TRIPLE} (release mode)..."; fi
cd "${REPO_ROOT}"
# One output dir per flavor: a concurrent build of the other flavor cannot replace release/armd
# between compilation and the copy into the package.
TARGET_DIR="${CUSTOM_TARGET_DIR:-${REPO_ROOT}/target/deb-${FLAVOR}}"
CARGO_ARGS=(build --release --target "${TARGET_TRIPLE}" --target-dir "${TARGET_DIR}")
FEATURES_LIST=()
if [ "$FLAVOR" = "recamera" ]; then
    FEATURES_LIST+=(xthead-ncc)
fi
EXTRA_FEATURES_CLEAN="$(printf '%s' "${ARMD_EXTRA_FEATURES:-}" | tr -d '[:space:]' | sed -E 's/,+/,/g; s/^,//; s/,$//')"
if [ -n "${EXTRA_FEATURES_CLEAN}" ]; then
    FEATURES_LIST+=("${EXTRA_FEATURES_CLEAN}")
fi
if [ "${#FEATURES_LIST[@]}" -gt 0 ]; then
    FEATURES_ARG="$(IFS=,; echo "${FEATURES_LIST[*]}")"
    CARGO_ARGS+=(--features "${FEATURES_ARG}")
fi
echo "      + cargo ${CARGO_ARGS[*]}"
if [ "$DRY_RUN" -eq 1 ]; then
    exit 0
fi
mkdir -p "${TARGET_DIR}"
# The cockpit's jog WASM module, embedded in armd (build.rs reads ARMD_JOG_WASM). The digest
# pin ARMD_JOG_WASM_SHA256 (the sha256 the CI jog-wasm job reports for the tested artifact) is
# required: a preset ARMD_JOG_WASM (the CI artifact) must match it, and a rebuild through
# scripts/build_jog_wasm.sh (the CI build path, without the riscv RUSTFLAGS above) must
# reproduce it. Without the pin the build stops.
if [ -z "${ARMD_JOG_WASM_SHA256:-}" ]; then
    echo "Error: set ARMD_JOG_WASM_SHA256 to the CI-tested jog WASM digest (and ARMD_JOG_WASM to its file)" >&2
    exit 1
fi
if [ -n "${ARMD_JOG_WASM:-}" ]; then
    JOG_WASM="${ARMD_JOG_WASM}"
else
    JOG_WASM="${TARGET_DIR}/jog-wasm/armd_jog.wasm"
    env -u RUSTFLAGS "${REPO_ROOT}/scripts/build_jog_wasm.sh" "${JOG_WASM}"
fi
if [ "$(sha256sum "${JOG_WASM}" | cut -d' ' -f1)" != "${ARMD_JOG_WASM_SHA256}" ]; then
    echo "Error: ${JOG_WASM} sha256 differs from ARMD_JOG_WASM_SHA256 ${ARMD_JOG_WASM_SHA256}" >&2
    exit 1
fi
echo "      jog wasm: ${JOG_WASM} sha256 ${ARMD_JOG_WASM_SHA256}"
export ARMD_JOG_WASM="${JOG_WASM}"
cargo "${CARGO_ARGS[@]}"

BIN_PATH="${TARGET_DIR}/${TARGET_TRIPLE}/release/armd"
if [ ! -f "${BIN_PATH}" ]; then
    echo "Error: compiled binary not found at ${BIN_PATH}" >&2
    exit 1
fi

BIN_SIZE=$(ls -lh "${BIN_PATH}" | awk '{print $5}')
echo "      Binary successfully compiled: ${BIN_PATH} (${BIN_SIZE})"

DIST_DIR="${REPO_ROOT}/dist"
mkdir -p "${DIST_DIR}"

# Lite flavor: core only. Deterministic tarball (sorted, root-owned, fixed mtime).
if [ "$FLAVOR" = "lite" ]; then
    LITE_NAME="armd-lite_${VERSION}_riscv64"
    LITE_STAGING="${TARGET_DIR}/lite_staging/${LITE_NAME}"
    rm -rf "${LITE_STAGING}"
    mkdir -p "${LITE_STAGING}"
    echo "[2/3] Assembling ${LITE_NAME}..."
    cp -f "${BIN_PATH}" "${LITE_STAGING}/armd"
    chmod 0755 "${LITE_STAGING}/armd"
    cp -f "${REPO_ROOT}/LICENSE" "${REPO_ROOT}/THIRD_PARTY_NOTICES.md" "${LITE_STAGING}/"
    chmod 0644 "${LITE_STAGING}/LICENSE" "${LITE_STAGING}/THIRD_PARTY_NOTICES.md"
    OUTPUT_TAR="${DIST_DIR}/${LITE_NAME}.tar.gz"
    echo "[3/3] Packing ${OUTPUT_TAR}..."
    tar --sort=name --owner=0 --group=0 --numeric-owner --mtime='@0' \
        -C "${LITE_STAGING}/.." -cf - "${LITE_NAME}" | gzip -n -9 > "${OUTPUT_TAR}"
    tar -tvzf "${OUTPUT_TAR}"
    echo "====================================================================="
    echo "Build complete!"
    echo "Lite artifact: ${OUTPUT_TAR}"
    echo "Size:          $(ls -lh "${OUTPUT_TAR}" | awk '{print $5}')"
    echo "====================================================================="
    exit 0
fi

# 2. rebot-vision (C++, SG2002 SDK)
if [ -n "${REBOT_VISION_BIN:-}" ]; then
    VISION_BIN="${REBOT_VISION_BIN}"
    echo "[2/5] Using prebuilt rebot-vision: ${VISION_BIN}"
else
    echo "[2/5] Building rebot-vision in container ${RECAMERA_DOCKER}..."
    # build_vision.sh copies its own generation here under its publish lock; the shared
    # target/vision-riscv/current may be switched by a concurrent build
    VISION_COPY="${TARGET_DIR}/deb_vision.$$"
    rm -rf "${VISION_COPY}"
    trap 'rm -rf "${VISION_COPY}"' EXIT
    REBOT_VISION_COPY_TO="${VISION_COPY}" "${SCRIPT_DIR}/build_vision.sh"
    VISION_BIN="${VISION_COPY}/rebot-vision"
fi
if [ ! -f "${VISION_BIN}" ]; then
    echo "Error: rebot-vision binary not found at ${VISION_BIN}" >&2
    exit 1
fi

# 3. Prepare staging directory
STAGING_DIR="${CUSTOM_STAGING_DIR:-${TARGET_DIR}/deb_staging/rebot-teleop}"
rm -rf "${STAGING_DIR}"
mkdir -p "${STAGING_DIR}/DEBIAN"
mkdir -p "${STAGING_DIR}/etc/init.d"
mkdir -p "${STAGING_DIR}/usr/bin"
mkdir -p "${STAGING_DIR}/usr/local/bin"
mkdir -p "${STAGING_DIR}/usr/share/rebot-teleop"
mkdir -p "${STAGING_DIR}/usr/share/doc/rebot-teleop"

echo "[3/5] Assembling rootfs staging structure..."

# Copy runtime files
cp -f "${PACKAGING_DIR}/rootfs/etc/init.d/K92rebot-teleop" "${STAGING_DIR}/etc/init.d/K92rebot-teleop"
chmod 0755 "${STAGING_DIR}/etc/init.d/K92rebot-teleop"
# No S92 link in the package: postinst creates it only on devices without the reCamera console.

cp -r "${PACKAGING_DIR}/rootfs/usr/share/rebot-teleop/"* "${STAGING_DIR}/usr/share/rebot-teleop/"

# rebot Python SDK (stdlib only) for user programs run by rebot-app-run: the rebot/ package
# of a rebot-companion checkout (REBOT_SDK_DIR), without __pycache__
{
    SDK_DEST="${STAGING_DIR}/usr/share/rebot-teleop/python"
    mkdir -p "${SDK_DEST}"
    (cd "${REBOT_SDK_DIR}" && find rebot -name __pycache__ -prune -o -type f ! -name '*.pyc' -print) |
        while IFS= read -r f; do
            mkdir -p "${SDK_DEST}/$(dirname "$f")"
            cp -f "${REBOT_SDK_DIR}/$f" "${SDK_DEST}/$f"
        done
    echo "      rebot Python SDK copied from ${REBOT_SDK_DIR}/rebot"
}

# Arm profiles (the kit's is loaded by the init script with --config), their URDFs and the cockpit
# 3D models: B601-DM, SO-ARM101, B601-RS, Star ARM102. Fails when a declared file is missing.
"${SCRIPT_DIR}/stage_model_assets.sh" "${REPO_ROOT}" "${STAGING_DIR}/usr/share/rebot-teleop"
if [ -f "${REPO_ROOT}/profiles/so_arm100.json" ]; then
    cp -f "${REPO_ROOT}/profiles/so_arm100.json" "${STAGING_DIR}/usr/share/rebot-teleop/profile/so_arm100.json"
fi
# Tool packs shipped with the kit (e.g. /usr/share/rebot-teleop/tools/electronic-sucker/tool.json)
if [ -d "${REPO_ROOT}/kits/recamera-b601dm/tools" ]; then
    mkdir -p "${STAGING_DIR}/usr/share/rebot-teleop/tools"
    cp -rf "${REPO_ROOT}/kits/recamera-b601dm/tools/." "${STAGING_DIR}/usr/share/rebot-teleop/tools/"
fi

# Bundled vision models from kits/recamera-b601dm/vision/models/models.tsv ->
# /usr/share/rebot-teleop/models/ (read-only package payload, owned by the package).
MODELS_MANIFEST="${REPO_ROOT}/kits/recamera-b601dm/vision/models/models.tsv"
MODELS_CACHE_DIR="${REBOT_MODELS_DIR:-${TARGET_DIR}/models-cache}"
MODELS_DEST="${STAGING_DIR}/usr/share/rebot-teleop/models"
if [ ! -f "${MODELS_MANIFEST}" ]; then
    echo "Error: vision models manifest not found at ${MODELS_MANIFEST}" >&2
    exit 1
fi
mkdir -p "${MODELS_DEST}" "${MODELS_CACHE_DIR}"
cp -f "${MODELS_MANIFEST}" "${MODELS_DEST}/models.tsv"
{
    missing_cache=0
    while IFS=$'\t' read -r m_role m_file m_md5 m_size m_ion m_url m_ship _rest; do
        [ -n "${m_role}" ] || continue
        case "${m_role}" in '#'*) continue ;; esac
        [ "${m_ship}" = "bundled" ] || continue
        if [ ! -f "${MODELS_CACHE_DIR}/${m_file}" ]; then
            missing_cache=1
        fi
    done < "${MODELS_MANIFEST}"
    if [ "${missing_cache}" -eq 1 ]; then
        echo "      Fetching missing bundled vision models into ${MODELS_CACHE_DIR}..."
        REBOT_MODELS_TSV="${MODELS_MANIFEST}" "${SCRIPT_DIR}/fetch_models.sh" "${MODELS_CACHE_DIR}" bundled
    fi
    bundled_count=0
    bundled_bytes=0
    while IFS=$'\t' read -r m_role m_file m_md5 m_size m_ion m_url m_ship _rest; do
        [ -n "${m_role}" ] || continue
        case "${m_role}" in '#'*) continue ;; esac
        [ "${m_ship}" = "bundled" ] || continue
        src="${MODELS_CACHE_DIR}/${m_file}"
        if [ ! -f "${src}" ]; then
            echo "Error: bundled model missing from cache: ${src}" >&2
            exit 1
        fi
        got_md5="$(md5sum "${src}" | awk '{print $1}')"
        if [ "${got_md5}" != "${m_md5}" ]; then
            echo "Error: md5 mismatch for bundled model ${m_file}: got ${got_md5}, expected ${m_md5}" >&2
            exit 1
        fi
        got_size="$(wc -c < "${src}" | tr -d ' ')"
        if [ -n "${m_size}" ] && [ "${m_size}" != "-" ] && [ "${got_size}" != "${m_size}" ]; then
            echo "Error: size mismatch for bundled model ${m_file}: got ${got_size}, expected ${m_size}" >&2
            exit 1
        fi
        cp -f "${src}" "${MODELS_DEST}/${m_file}"
        bundled_count=$((bundled_count + 1))
        bundled_bytes=$((bundled_bytes + got_size))
        echo "      Bundled model (${m_role}): ${m_file} (${got_size} B, md5 ${got_md5})"
    done < "${MODELS_MANIFEST}"
    if [ "${bundled_count}" -eq 0 ]; then
        echo "Error: no bundled models listed in ${MODELS_MANIFEST}" >&2
        exit 1
    fi
    echo "      Bundled ${bundled_count} model(s) into /usr/share/rebot-teleop/models (${bundled_bytes} B raw)"
}

# Gallery manifest: its "version" is the package version (the console reports it as the
# installed version), written here so the two cannot differ.
MANIFEST="${STAGING_DIR}/usr/share/rebot-teleop/rebot-teleop.json"
sed -i -E 's/^(  "version": )"[^"]*"/\1"'"${VERSION}"'"/' "${MANIFEST}"
if ! grep -q "^  \"version\": \"${VERSION}\"," "${MANIFEST}"; then
    echo "Error: could not set \"version\": \"${VERSION}\" in ${MANIFEST}" >&2
    exit 1
fi
find "${STAGING_DIR}/usr/share/rebot-teleop" -type f -exec chmod 0644 {} +
chmod 0755 "${STAGING_DIR}/usr/share/rebot-teleop/rebot-vision-run"
chmod 0755 "${STAGING_DIR}/usr/share/rebot-teleop/rebot-models-check"
chmod 0755 "${STAGING_DIR}/usr/share/rebot-teleop/rebot-app-run"
chmod 0755 "${STAGING_DIR}/usr/share/rebot-teleop/rebot-app-user"

# rebot-vision and the licence notices for the code it contains
cp -f "${VISION_BIN}" "${STAGING_DIR}/usr/bin/rebot-vision"
chmod 0755 "${STAGING_DIR}/usr/bin/rebot-vision"
cp -f "${REPO_ROOT}/LICENSE" "${REPO_ROOT}/THIRD_PARTY_NOTICES.md" \
    "${REPO_ROOT}/kits/recamera-b601dm/vision/LICENSE-APACHE" "${STAGING_DIR}/usr/share/doc/rebot-teleop/"
chmod 0644 "${STAGING_DIR}/usr/share/doc/rebot-teleop/"*

# Copy compiled binary to usr/bin/armd and provide backward-compatible symlink at usr/local/bin/armd
cp -f "${BIN_PATH}" "${STAGING_DIR}/usr/bin/armd"
chmod 0755 "${STAGING_DIR}/usr/bin/armd"
ln -sf /usr/bin/armd "${STAGING_DIR}/usr/local/bin/armd"

# Copy debian control scripts
cp -f "${PACKAGING_DIR}/debian/postinst" "${STAGING_DIR}/DEBIAN/postinst"
cp -f "${PACKAGING_DIR}/debian/prerm" "${STAGING_DIR}/DEBIAN/prerm"
chmod 0755 "${STAGING_DIR}/DEBIAN/postinst" "${STAGING_DIR}/DEBIAN/prerm"

# Compute installed size in KB
INSTALLED_SIZE=$(du -ks "${STAGING_DIR}" | awk '{print $1}')

# Process control file
sed -e "s/^Version:.*/Version: ${VERSION}/" \
    -e "s/^Installed-Size:.*/Installed-Size: ${INSTALLED_SIZE}/" \
    "${PACKAGING_DIR}/debian/control" > "${STAGING_DIR}/DEBIAN/control"
chmod 0644 "${STAGING_DIR}/DEBIAN/control"

# 3. Build deb package with gzip compression & root ownership (opkg/dpkg compliant)
echo "[4/5] Packaging deb archive with dpkg-deb..."
DEB_NAME="rebot-teleop_${VERSION}_riscv64.deb"
OUTPUT_DEB="${CUSTOM_OUTPUT_DEB:-${DIST_DIR}/${DEB_NAME}}"
mkdir -p "$(dirname "${OUTPUT_DEB}")"

dpkg-deb -Zgzip --root-owner-group --build "${STAGING_DIR}" "${OUTPUT_DEB}"

# 4. Verify output package
echo "[5/5] Verifying generated deb package..."
dpkg-deb -I "${OUTPUT_DEB}"
echo "---------------------------------------------------------------------"
dpkg-deb -c "${OUTPUT_DEB}"
DEB_LIST="$(dpkg-deb -c "${OUTPUT_DEB}" | awk '{print $NF}')"
for f in profile/rebot-b601dm.json profile/so_arm101.json profile/rebot_b601_rs.json profile/rebot_b601_rs_bench1.json profile/star_arm102.json profile/star_arm102_bench1.json \
    assets/reBot-DevArm_gripper.urdf assets/meshes/manifest.json assets/meshes/arm.bin assets/meshes/NOTICE.md \
    assets/so101_new_calib.urdf assets/so101_meshes/manifest.json assets/so101_meshes/arm.bin assets/so101_meshes/NOTICE.md \
    assets/ReBot_Arm_RS.urdf assets/b601rs_meshes/manifest.json assets/b601rs_meshes/arm.bin assets/b601rs_meshes/NOTICE.md \
    assets/star_arm102.placeholder.urdf; do
    if ! printf '%s\n' "${DEB_LIST}" | grep -qx "./usr/share/rebot-teleop/${f}"; then
        echo "Error: ${OUTPUT_DEB} lacks /usr/share/rebot-teleop/${f}" >&2
        exit 1
    fi
done
echo "Model assets present: B601-DM, SO-ARM101, B601-RS, Star ARM102 (profiles, URDFs, meshes, notices)"

DEB_BYTES=$(wc -c < "${OUTPUT_DEB}" | tr -d ' ')
echo "====================================================================="
echo "Build complete!"
echo "Package artifact: ${OUTPUT_DEB}"
echo "Package size:     $(ls -lh "${OUTPUT_DEB}" | awk '{print $5}') (${DEB_BYTES} B)"
echo "====================================================================="
