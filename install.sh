#!/bin/bash
# Install script for mi48 library
# This installs the library to $HOME/.local

set -euo pipefail

INSTALL_PREFIX="${HOME}/.local"

if [ ! -d "build" ]; then
    echo "Error: build directory not found. Please run ./build.sh first."
    exit 1
fi

echo "Installing mi48 library to ${INSTALL_PREFIX}..."

cd build
if ! cmake --install . --prefix "${INSTALL_PREFIX}"; then
    echo ""
    echo "Installation failed."
    echo "If you see a permission error for ${INSTALL_PREFIX}/lib/cmake/mi48/mi48Targets.cmake,"
    echo "fix ownership and retry:"
    echo "  chown -R \"${USER}:${USER}\" \"${INSTALL_PREFIX}/lib/cmake/mi48\""
    exit 1
fi

echo ""
echo "Installation complete!"
echo "Library installed to: ${INSTALL_PREFIX}/lib"
echo "Headers installed to: ${INSTALL_PREFIX}/include"
echo "CMake config installed to: ${INSTALL_PREFIX}/lib/cmake/mi48"
