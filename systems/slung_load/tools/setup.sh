#!/usr/bin/env bash
# usage: setup.sh
#
# What the planning tools need, outside git: a virtual environment in build/slung_load_tools/venv and acados
# in .upstream/slung_load/acados. A second run changes nothing. Prints the lines that activate it. The
# tools are for a developer: nothing that is built or flown needs them.
set -euo pipefail

here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
root=$(cd -- "$here/../../.." && pwd -P)
venv=$root/build/slung_load_tools/venv
acados=$root/.upstream/slung_load/acados
tag=v0.6.2
case $(uname -sm) in  # acados finds the kernels of an x86 by itself; on an ARM it would take the ones in plain C
  "Darwin arm64") target=ARMV8A_APPLE_M1 ;;
  "Linux aarch64") target=ARMV8A_ARM_CORTEX_A57 ;;
  *) target=X64_AUTOMATIC ;;
esac
built=$acados/lib/.built-$tag-$target

if [ ! -f "$built" ]; then
  rm -rf "$acados"
  git clone --quiet --depth 1 --branch "$tag" --recurse-submodules --shallow-submodules \
    https://github.com/acados/acados.git "$acados"
  cmake -S "$acados" -B "$acados/build" -DCMAKE_BUILD_TYPE=Release \
    -DBLASFEO_TARGET=$target -DACADOS_WITH_OPENMP=OFF -DACADOS_INSTALL_DIR="$acados" \
    -DCMAKE_INSTALL_RPATH="$acados/lib" > /dev/null
  # one of BLASFEO's ARM kernels looks for this generated header among the sources
  cp "$acados/build/external/blasfeo/include/blasfeo_target.h" "$acados/external/blasfeo/include/"
  cmake --build "$acados/build" --target install --parallel "$("$root/scripts/build-jobs.sh")" > /dev/null
  touch "$built"
fi

if [ ! -x "$acados/bin/t_renderer" ] || ! cmp -s "$here/requirements.txt" "$venv/.installed"; then
  "${PYTHON:-python3}" -m venv "$venv"
  "$venv/bin/pip" install --quiet -r "$here/requirements.txt" -e "$acados/interfaces/acados_template"
  # the template renderer of acados, which it would otherwise ask about at the first use
  ACADOS_SOURCE_DIR="$acados" "$venv/bin/python" -c \
    'from acados_template.utils import get_tera; get_tera()' > /dev/null
  cp "$here/requirements.txt" "$venv/.installed"
fi

echo "source $venv/bin/activate"
echo "export ACADOS_SOURCE_DIR=$acados"
