#!/usr/bin/env bash
# Gera o APK. Rode como usuário comum, em Debian/Ubuntu (ou dentro do distrobox).
set -euo pipefail
cd "$(dirname "$0")"
sudo apt-get update
sudo apt-get install -y git zip unzip openjdk-17-jdk python3-venv python3-dev build-essential \
  autoconf automake libtool libtool-bin pkg-config cmake libffi-dev libssl-dev zlib1g-dev rustup \
  || echo "AVISO: algum pacote falhou; no Debian 13 use openjdk-21-jdk."
rustup default stable
cp ../RRFS_Cliente/{rede.py,cripto_l2.py} .
python3 -m venv .venv
. .venv/bin/activate
pip install buildozer cython setuptools
buildozer android debug
echo "APK em $(pwd)/bin/"
