#!/bin/bash
# Set up Flexiv MuJoCo: create a Python virtual environment in .venv/ with
# MuJoCo, flexivsimplugin and flexivrdk. The bridge app uses RDK to pull each
# robot's calibration. The examples run from this repo, with .venv/bin/python.
#
# Re-run it to upgrade the packages to the newest patch releases of their lines.

# Absolute path of this script
SCRIPT_PATH="$(dirname "$(readlink -f "$0")")"
set -euo pipefail

usage() {
    cat <<USAGE
Usage: $(basename "$0") [OPTIONS]

Options:
  -v, --plugin-version VER  Install exactly this flexivsimplugin version. By
                            default, the newest patch release in the line of
                            the COMPATIBLE_SIM_PLUGIN_VER the bridge app pins,
                            e.g. 1.3.x for 1.3.1, and no older than it, is
                            installed.
  -r, --rdk-version VER     Install exactly this flexivrdk version. By default,
                            the newest release in the COMPATIBLE_RDK_VER line
                            the bridge app pins, e.g. 1.9.x, is installed. Each
                            Elements Studio version needs its own RDK release:
                            see README.md.
  --rdk-test-pypi           Install flexivrdk from the PyPI test server instead
                            of the real one. Use for a release candidate that
                            has not been published yet.
  --plugin-test-pypi        Same for flexivsimplugin. The test server also holds
                            its dev builds, so the newest one, not the release,
                            is installed unless --plugin-version pins it.
  -p, --python PYTHON       The Python to create the environment with (default:
                            python3). flexivsimplugin and flexivrdk have wheels
                            for Python 3.10, 3.12 and 3.14, and MuJoCo needs 3.11
                            or newer, so it must be 3.12 or 3.14.
  -h, --help                Show this help and exit.
USAGE
}

# Parse arguments
PLUGIN_VER=""
RDK_VER=""
RDK_TEST_PYPI=false
PLUGIN_TEST_PYPI=false
PYTHON=python3
needs_value() {
    if [ "$2" -lt 2 ]; then
        echo "Error: $1 needs a value, e.g. $1 $3" >&2
        exit 1
    fi
}
while [ "$#" -gt 0 ]; do
    case "$1" in
        -v|--plugin-version) needs_value "$1" "$#" 1.3.1; PLUGIN_VER="$2"; shift 2 ;;
        -r|--rdk-version)    needs_value "$1" "$#" 1.9.3; RDK_VER="$2"; shift 2 ;;
        -p|--python)         needs_value "$1" "$#" python3.12; PYTHON="$2"; shift 2 ;;
        --rdk-test-pypi)     RDK_TEST_PYPI=true; shift ;;
        --plugin-test-pypi)  PLUGIN_TEST_PYPI=true; shift ;;
        -h|--help)           usage; exit 0 ;;
        *)                   echo "Error: unknown argument: $1" >&2; usage >&2; exit 1 ;;
    esac
done

# The Python: one the plugin and RDK have wheels for, and MuJoCo runs on
if ! command -v "$PYTHON" >/dev/null 2>&1; then
    echo "Error: no $PYTHON. Pass the Python 3.12 or 3.14 to use with --python." >&2
    exit 1
fi
PY_VER=$("$PYTHON" -c 'import sys; print(f"{sys.version_info[0]}.{sys.version_info[1]}")')
if [ "$PY_VER" != "3.12" ] && [ "$PY_VER" != "3.14" ]; then
    echo "Error: $PYTHON is Python $PY_VER, but flexivsimplugin and MuJoCo both run only on" >&2
    echo "Python 3.12 and 3.14. Pass one of them with --python, e.g. --python python3.12." >&2
    exit 1
fi

# The robot models (MJCF) and their kinematics templates are flexiv_sim_assets,
# the submodule at assets/. A plain `git clone` without --recurse-submodules, or
# a GitHub source archive, leaves assets/ empty.
if [ ! -d "$SCRIPT_PATH/assets/mjcf" ] && command -v git >/dev/null 2>&1 \
        && git -C "$SCRIPT_PATH" rev-parse --is-inside-work-tree >/dev/null 2>&1; then
    echo "Fetching the robot models (the assets/ submodule) ..."
    git -C "$SCRIPT_PATH" submodule update --init assets
fi
if [ ! -d "$SCRIPT_PATH/assets/mjcf" ]; then
    cat >&2 <<MISSING
Error: $SCRIPT_PATH/assets/ has no robot models. It is the flexiv_sim_assets
submodule (https://github.com/flexivrobotics/flexiv_sim_assets). Fetch it from
the root of this repo:
    git submodule update --init
Without git, e.g. from a source archive, download the flexiv_sim_assets release
named in README.md and unpack it into assets/.
MISSING
    exit 1
fi

# Take the plugin and RDK release lines from the bridge app unless a version
# was given, so there is a single source of truth for which versions this
# release expects. Installing the newest patch release in a line picks up fixes.
bridge_app=$SCRIPT_PATH/examples/flexiv_mujoco_bridge_app.py
release_line() {
    local line
    line=$(sed -n "s/^$1 *= *\"\(.*\)\"/\1/p" "$bridge_app")
    if [ -z "$line" ]; then
        echo "Error: could not read $1 from $bridge_app." >&2
        exit 1
    fi
    echo "$line"
}
if [ -n "$PLUGIN_VER" ]; then
    PLUGIN_SPEC="flexivsimplugin==$PLUGIN_VER"
else
    # The oldest compatible release, e.g. 1.3.1, or a later one in its line, 1.3.x
    PLUGIN_OLDEST=$(release_line COMPATIBLE_SIM_PLUGIN_VER)
    PLUGIN_SPEC="flexivsimplugin>=$PLUGIN_OLDEST,==${PLUGIN_OLDEST%.*}.*"
fi
if [ -n "$RDK_VER" ]; then
    RDK_SPEC="flexivrdk==$RDK_VER"
else
    RDK_SPEC="flexivrdk==$(release_line COMPATIBLE_RDK_VER).*"
fi

# The virtual environment
VENV=$SCRIPT_PATH/.venv
if [ -x "$VENV/bin/python" ]; then
    VENV_VER=$("$VENV/bin/python" -c 'import sys; print(f"{sys.version_info[0]}.{sys.version_info[1]}")')
    if [ "$VENV_VER" != "$PY_VER" ]; then
        echo "Error: $VENV has Python $VENV_VER, not $PY_VER. Remove it to create it anew." >&2
        exit 1
    fi
else
    echo "Creating $VENV with Python $PY_VER ..."
    if ! "$PYTHON" -m venv "$VENV"; then
        echo "Error: $PYTHON could not create a virtual environment. On Ubuntu, install" >&2
        echo "python$PY_VER-venv." >&2
        exit 1
    fi
fi
PY=$VENV/bin/python

# Each package is installed on its own, as each may come from a different server
pip_install() {
    local from_test_pypi=$1 spec=$2
    if $from_test_pypi; then
        echo "Installing $spec from the PyPI test server ..."
        # Only the package itself is a test build, so real PyPI stays available
        # for its deps.
        "$PY" -m pip install --upgrade \
            --index-url https://test.pypi.org/simple/ \
            --extra-index-url https://pypi.org/simple/ \
            "$spec"
    else
        echo "Installing $spec ..."
        "$PY" -m pip install --upgrade "$spec"
    fi
}
echo "Installing MuJoCo ..."
"$PY" -m pip install --upgrade -r "$SCRIPT_PATH/requirements.txt"
pip_install "$PLUGIN_TEST_PYPI" "$PLUGIN_SPEC"
pip_install "$RDK_TEST_PYPI" "$RDK_SPEC"

# Confirm the interpreter can actually import what was just installed, so a
# broken wheel is caught here rather than part-way into a run.
echo "Verifying ..."
"$PY" -c "import mujoco; print('mujoco', mujoco.__version__)"
"$PY" -c "import flexivsimplugin as f; print('flexivsimplugin', f.__version__)"
"$PY" -c "import flexivrdk as r; print('flexivrdk', r.__version__)"

echo ">>>>>>>>>> Setup finished <<<<<<<<<<"
echo "Run the bridge app with:"
echo "  $PY $SCRIPT_PATH/examples/flexiv_mujoco_bridge_app.py \\"
echo "    --config $SCRIPT_PATH/examples/single_arm_app_config.yaml"
