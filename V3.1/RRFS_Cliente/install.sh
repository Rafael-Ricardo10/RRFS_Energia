#!/usr/bin/env bash
# Instalador do cliente RRFS Energia (distrobox + Debian). Rode como usuário comum.
# Uso: ./install.sh [--sem-autostart] [--sem-apt] [--desinstalar]
set -uo pipefail
ID=rrfs-energia
ORIGEM="$(cd "$(dirname "$0")" && pwd)"
DATA="${XDG_DATA_HOME:-$HOME/.local/share}"
CONF="${XDG_CONFIG_HOME:-$HOME/.config}"
DESTINO="$DATA/RRFS/RRFS_Energia"
APPS="$DATA/applications"
ATALHO="$APPS/$ID.desktop"
AUTO_ARQ="$CONF/autostart/$ID.desktop"
CONTAINER=debian
IMAGEM=docker.io/library/debian:13
ARQUIVOS="rrfs_cliente.py rede.py cripto_l2.py versao.txt requirements.txt"
AUTO=1; APT=1; REMOVER=0
for a in "$@"; do case "$a" in
  --sem-autostart) AUTO=0 ;; --sem-apt) APT=0 ;; --desinstalar) REMOVER=1 ;;
  *) echo "opção desconhecida: $a"; exit 1 ;;
esac; done
die() { echo "ERRO: $*" >&2; exit 1; }
passo() { echo; echo "== $*"; }
caches() {
  command -v update-desktop-database >/dev/null && update-desktop-database "$APPS" 2>/dev/null
  command -v kbuildsycoca6 >/dev/null && kbuildsycoca6 >/dev/null 2>&1
  return 0
}
[ "$(id -u)" -ne 0 ] || die "não use sudo: rode como usuário comum."

if [ "$REMOVER" = 1 ]; then
  pkill -f "$DESTINO/rrfs_cliente.py" 2>/dev/null
  rm -f "$ATALHO" "$AUTO_ARQ"
  [ -d "$DESTINO" ] && find "$DESTINO" -mindepth 1 -maxdepth 1 ! -name dados -exec rm -rf {} +
  caches
  echo "Removido. Dados mantidos em $DESTINO/dados. O container e o grupo RRFS ficam (outros sistemas podem usar)."
  exit 0
fi
for f in $ARQUIVOS; do [ -f "$ORIGEM/$f" ] || die "falta $f: rode dentro da pasta do cliente."; done
[ "$ORIGEM" != "$DESTINO" ] || die "rode a partir da pasta baixada, não da instalada."

passo "1/5 distrobox no sistema"
PKGS=""
command -v distrobox >/dev/null || PKGS="distrobox"
command -v podman >/dev/null || command -v docker >/dev/null || PKGS="$PKGS podman uidmap passt"
if [ -n "$PKGS" ]; then
  [ "$APT" = 1 ] || die "instale: $PKGS"
  echo "Instalando $PKGS (digite a senha do ROOT)"
  su -l root -c "apt-get update && apt-get install -y $PKGS" || die "não foi possível instalar o distrobox."
  hash -r
else
  echo "distrobox já instalado"
fi

passo "2/5 container Debian"
LISTA="$(distrobox list --no-color </dev/null 2>/dev/null)"
if ! echo "$LISTA" | awk -F'|' 'NR>1{gsub(/ /,"",$2); print $2}' | grep -qx "$CONTAINER"; then
  OUTRO="$(echo "$LISTA" | awk -F'|' 'NR>1{n=$2; gsub(/ /,"",n); if ($4 ~ /debian/) {print n; exit}}')"
  if [ -n "$OUTRO" ]; then
    CONTAINER="$OUTRO"
  else
    if command -v podman >/dev/null && podman image exists "$IMAGEM"; then echo "imagem Debian já baixada"
    else echo "a imagem Debian será baixada"; fi
    distrobox create --name "$CONTAINER" --image "$IMAGEM" --yes </dev/null || die "falha ao criar o container."
  fi
fi
echo "container: $CONTAINER"
dbx() { distrobox enter "$CONTAINER" -- "$@" </dev/null; }
dbx true || die "não foi possível iniciar o container."

passo "3/5 pacotes no container"
if [ "$APT" = 1 ]; then
  dbx sudo apt-get update -qq
  dbx sudo env DEBIAN_FRONTEND=noninteractive apt-get install -y -qq python3 python3-venv ca-certificates \
    libgl1 libegl1 libdbus-1-3 libglib2.0-0 libfontconfig1 libfreetype6 libsm6 libice6 \
    libxkbcommon0 libxkbcommon-x11-0 libxcb-cursor0 libxcb-icccm4 libxcb-image0 libxcb-keysyms1 \
    libxcb-randr0 libxcb-render-util0 libxcb-shape0 libxcb-xinerama0 libxcb-xkb1 \
    libwayland-client0 libwayland-cursor0 libwayland-egl1 fonts-dejavu-core fonts-noto-color-emoji \
    || die "falha ao instalar os pacotes."
fi

passo "4/5 programa e ambiente virtual em $DESTINO"
pkill -f "$DESTINO/rrfs_cliente.py" 2>/dev/null
mkdir -p "$DESTINO/dados" "$DESTINO/logs"
for f in $ARQUIVOS; do cp "$ORIGEM/$f" "$DESTINO/" || die "falha ao copiar $f."; done
# dados de uma versão que rodava na própria pasta baixada (chave e ID do cliente)
if [ -d "$ORIGEM/dados/identidade" ] && [ ! -d "$DESTINO/dados/identidade" ]; then
  cp -a "$ORIGEM/dados/." "$DESTINO/dados/" && echo "dados anteriores copiados"
fi
chmod 700 "$DESTINO" "$DESTINO/dados"
PY="$DESTINO/venv/bin/python"
dbx "$PY" -c 'import sys' >/dev/null 2>&1 || { rm -rf "$DESTINO/venv"; dbx python3 -m venv "$DESTINO/venv" || die "falha no venv."; }
dbx "$PY" -m pip install -q -r "$DESTINO/requirements.txt" || die "falha no pip."
dbx "$PY" -c 'import PyQt6.QtWidgets, cryptography, nacl.bindings' || die "bibliotecas com problema."
dbx env QT_QPA_PLATFORM=offscreen "$PY" "$DESTINO/rrfs_cliente.py" --gerar-icone >/dev/null 2>&1
cp "$DESTINO/dados/icones/rrfs.png" "$DESTINO/logo.png" || die "falha ao gerar o ícone."

passo "5/5 atalho no menu, grupo RRFS"
mkdir -p "$APPS" "$DATA/desktop-directories" "$CONF/menus/applications-merged"
cat > "$DESTINO/executar.sh" <<FIM
#!/usr/bin/env bash
exec distrobox enter "$CONTAINER" -- "$PY" "$DESTINO/rrfs_cliente.py" >"$DESTINO/logs/erros.log" 2>&1 </dev/null
FIM
chmod 755 "$DESTINO/executar.sh"
# o grupo é de todos os sistemas RRFS: só cria o que ainda não existe
if [ ! -f "$DATA/desktop-directories/rrfs.directory" ]; then
  cp "$DESTINO/logo.png" "$DATA/RRFS/grupo.png"
  printf '[Desktop Entry]\nType=Directory\nName=RRFS\nIcon=%s\n' "$DATA/RRFS/grupo.png" > "$DATA/desktop-directories/rrfs.directory"
fi
if [ ! -f "$CONF/menus/applications-merged/rrfs.menu" ]; then
cat > "$CONF/menus/applications-merged/rrfs.menu" <<'FIM'
<!DOCTYPE Menu PUBLIC "-//freedesktop//DTD Menu 1.0//EN" "http://www.freedesktop.org/standards/menu-spec/menu-1.0.dtd">
<Menu>
  <Name>Applications</Name>
  <Menu>
    <Name>RRFS</Name>
    <Directory>rrfs.directory</Directory>
    <Include><Category>X-RRFS</Category></Include>
  </Menu>
</Menu>
FIM
fi
printf '[Desktop Entry]\nType=Application\nName=RRFS Energia\nExec="%s"\nIcon=%s\nTerminal=false\nCategories=X-RRFS;\nStartupWMClass=%s\n' \
  "$DESTINO/executar.sh" "$DESTINO/logo.png" "$ID" > "$ATALHO"
if [ "$AUTO" = 1 ]; then mkdir -p "$CONF/autostart"; cp "$ATALHO" "$AUTO_ARQ"; else rm -f "$AUTO_ARQ"; fi
caches
echo; echo "PRONTO. Abra o menu > RRFS > RRFS Energia."
