#!/usr/bin/env bash
# Uso: ./construir_mobile.sh [android|iphone|tudo|usb|instalar]   (sem argumento mostra um menu)
set -euo pipefail
cd "$(dirname "$0")"; R="$PWD"; B="$R/build-mobile"; A="$B/app"; OUT="$R/raiz"
ALVO="${1:-}"; REPO="${REPO_IOS:-rrfs-energia-ios-build}"
PENDENTE="$B/instalar-pendente"      # criado quando o IPA fica pronto
no_container() { [ -f /run/.containerenv ] || [ -f /.dockerenv ] || [ -n "${CONTAINER_ID:-}" ]; }
if [ -z "$ALVO" ] && [ -f "$PENDENTE" ] && ! no_container; then
  read -rp "IPA pronto. Continuar a instalação no iPhone? [S/n] " op
  case "$op" in n|N) rm -f "$PENDENTE";; *) ALVO=instalar;; esac
fi
if [ -z "$ALVO" ]; then
  echo "O que compilar?  1) Android   2) iPhone   3) os dois   4) preparar iPhone no cabo USB   5) instalar no iPhone (IPA já pronto)"
  read -rp "Escolha [1-5]: " op
  case "$op" in 1) ALVO=android;; 2) ALVO=iphone;; 3) ALVO=tudo;; 4) ALVO=usb;; 5) ALVO=instalar;; *) echo "opção inválida"; exit 1;; esac
fi
SUDO=sudo; [ "$(id -u)" = 0 ] && SUDO=
# instala com sudo somente o que ainda não está instalado
dependencias() {
  local falta=() p
  for p in "$@"; do
    dpkg-query -W -f='${Status}' "$p" 2>/dev/null | grep -q "ok installed" || falta+=("$p")
  done
  [ ${#falta[@]} = 0 ] && { echo "Dependências: ok"; return 0; }
  echo "Instalando: ${falta[*]}"
  $SUDO apt-get update -qq
  $SUDO apt-get install -y -qq "${falta[@]}"
}

preparar_usb() {
  dependencias usbmuxd libimobiledevice-utils usbutils
  echo; echo "Conecte o iPhone com um cabo de DADOS, desbloqueie e deixe na tela inicial."
  read -rp "Pressione Enter quando estiver conectado..."
  if ! lsusb | grep -qi '05ac:'; then
    echo "PROBLEMA: o computador não detectou nenhum aparelho Apple no USB."
    echo "Por isso o 'Confiar' não aparece. Troque o cabo (alguns só carregam) e a porta,"
    echo "sem hub. Em máquina virtual ou WSL, o USB precisa ser repassado a ela."
    return 1
  fi
  echo "iPhone detectado no USB."
  $SUDO systemctl restart usbmuxd 2>/dev/null || true
  sleep 3
  if ! idevice_id -l | grep -q .; then
    echo "PROBLEMA: o serviço usbmuxd não enxergou o iPhone. Desconecte, reconecte e rode de novo."
    $SUDO systemctl status usbmuxd --no-pager 2>/dev/null | tail -n 8 || true
    return 1
  fi
  if idevicepair validate >/dev/null 2>&1; then
    echo "PRONTO: este computador JÁ é confiável (por isso a mensagem não aparece)."
    return 0
  fi
  local i saida
  for i in $(seq 12); do
    saida=$(idevicepair pair 2>&1) && { echo "PRONTO: computador autorizado."; return 0; }
    echo "[$i/12] $saida"
    echo "        Desbloqueie o iPhone, toque em Confiar e digite o código."
    sleep 5
  done
  echo "Não pareou. Envie as mensagens acima."
  return 1
}

# acha o iloader; se só o .deb foi baixado, pergunta e instala
achar_iloader() {
  local f pac
  command -v iloader 2>/dev/null && return 0
  for f in "$HOME"/Downloads/*[iI]loader*.AppImage "$R"/*[iI]loader*.AppImage; do
    [ -f "$f" ] && { chmod +x "$f"; echo "$f"; return 0; }
  done
  for f in "$HOME"/Downloads/*[iI]loader*.deb "$R"/*[iI]loader*.deb; do
    [ -f "$f" ] || continue
    read -rp "Instalar o pacote $f ? [s/N] " op </dev/tty >&2 || return 1
    [ "$op" = s ] || [ "$op" = S ] || return 1
    $SUDO apt-get install -y "$(realpath "$f")" >&2 || return 1
    pac=$(dpkg-deb -f "$f" Package)
    dpkg -L "$pac" | grep -m1 '/bin/' && return 0
  done
  return 1
}

# confere o cabo sem instalar nada: só precisa do usbmuxd
conferir_usb() {
  command -v usbmuxd >/dev/null || [ -x /usr/sbin/usbmuxd ] || {
    echo "Falta o usbmuxd neste sistema: sudo apt install usbmuxd"; return 1; }
  local i
  for i in 1 2 3; do
    read -rp "Conecte o iPhone com um cabo de DADOS, desbloqueie e pressione Enter..."
    grep -qs '^05ac$' "${SYSUSB:-/sys/bus/usb/devices}"/*/idVendor && {
      echo "iPhone detectado no USB. Se ele perguntar, toque em Confiar."; return 0; }
    echo "[$i/3] Nenhum aparelho Apple no USB. Troque o cabo ou a porta."
  done
  return 1
}

instalar_iphone() {
  ls "$OUT"/*.ipa >/dev/null 2>&1 || { echo "Não há IPA em $OUT. Rode antes a opção 2."; return 1; }
  ! no_container || { echo "Esta etapa é no terminal do HOST, fora da distrobox."; return 1; }
  [ "$(id -u)" != 0 ] || { echo "Rode sem sudo/root (usuário normal) para o iloader abrir na tela."; return 1; }
  conferir_usb || return 1
  local ILO
  ILO=$(achar_iloader) || {
    echo "iloader não encontrado. Baixe o arquivo Linux (AppImage ou .deb) em"
    echo "  https://github.com/nab138/iloader  (parte Releases)"
    echo "deixe na pasta Downloads e rode o script de novo."; return 1; }
  # o AppImage roda sem precisar instalar o FUSE no sistema
  APPIMAGE_EXTRACT_AND_RUN=1 nohup "$ILO" >"$B/iloader.log" 2>&1 &
  xdg-open "$OUT" >/dev/null 2>&1 || true
  rm -f "$PENDENTE"
  echo; echo "iloader aberto. Nele: entre com o Apple ID e importe o arquivo:"
  ls -1 "$OUT"/*.ipa | sed 's/^/  /'
}

# fim da compilação: para aqui; a instalação é feita no host
pausar() {
  touch "$PENDENTE"
  echo; echo "IPA pronto em $OUT. O script PAROU aqui."
  echo "Para instalar, abra um terminal do HOST (fora da distrobox) e rode:"
  echo "  cd \"$R\" && bash construir_mobile.sh"
}

if [ "$ALVO" = usb ]; then preparar_usb; exit; fi
if [ "$ALVO" = instalar ]; then mkdir -p "$B"; instalar_iphone; exit; fi
case "$ALVO" in android|iphone|tudo) ;; *) echo "uso: $0 [android|iphone|tudo|usb|instalar]"; exit 1;; esac
for f in main.py rede.py cripto_l2.py assets/icon.png; do
  [ -f "$f" ] || { echo "Falta $f na pasta $R"; exit 1; }; done
dependencias python3-venv git curl unzip xz-utils zip gh
PYV=3.12
rm -rf "$A"; mkdir -p "$A/assets" "$OUT" "$B/tmp"; export TMPDIR="$B/tmp"
cp main.py rede.py cripto_l2.py "$A/"; cp assets/icon.png "$A/assets/"
python3 -m venv "$B/venv"; . "$B/venv/bin/activate"
pip install -q --upgrade pip
pip install -q "flet[all]==1.1.5"
V=1.1.5
cat > "$A/pyproject.toml" <<TOML
[project]
name = "rrfs-energia"
version = "3.4.0"
requires-python = "==$PYV.*"
dependencies = ["flet-barcode-scanner", "flet==$V", "cryptography", "pynacl", "certifi"]

[tool.flet]
org = "org.rrfs"
product = "RRFS Energia"
permissions = ["camera"]
source_packages = ["flet-barcode-scanner"]

[tool.flet.dev_packages]
flet-barcode-scanner = "ext/flet-barcode-scanner"

[tool.flet.app]
exclude = ["ext"]

[tool.flet.android.permission]
"android.permission.INTERNET" = true
"android.permission.CAMERA" = true
"android.permission.ACCESS_NETWORK_STATE" = true
"android.permission.ACCESS_WIFI_STATE" = true
"android.permission.CHANGE_WIFI_MULTICAST_STATE" = true

[tool.flet.ios.info]
NSCameraUsageDescription = "Usado para ler o QR code do seu sistema de energia."
NSLocalNetworkUsageDescription = "Usado para conectar ao seu sistema de energia na rede local."
TOML

# Leitor de QR (câmera). Código de terceiro num app que guarda a chave do sistema:
# fica preso a um commit já conferido. Só troque depois de revisar o código novo.
LEITOR_COMMIT=bdd72f1
LEITOR="$A/ext/flet-barcode-scanner"
git clone -q https://github.com/AyberkA0/flet-barcode-scanner "$LEITOR"
git -C "$LEITOR" checkout -q "$LEITOR_COMMIT"
rm -rf "$LEITOR/.git" "$LEITOR/examples" "$LEITOR/docs"
# a extensão pede Flet 0.86; o app usa o 1.x
sed -i 's/^  flet: .*/  flet: any/' "$LEITOR/src/flutter/flet_barcode_scanner/pubspec.yaml"
# o leitor devolve o texto lido como resposta da chamada (é o que o main.py usa)
D="$LEITOR/src/flutter/flet_barcode_scanner/lib/src/barcode_scanner_control.dart"
sed -i 's/^\( *\)_scannerOpen = false;$/&\n\1return result?["raw_value"] ?? "";/' "$D"
grep -q 'return result?\["raw_value"\]' "$D" || { echo "ERRO: não consegui ajustar o leitor de QR"; exit 1; }

android() {
  (cd "$A" && flet build apk --yes --python-version "$PYV" --arch arm64-v8a armeabi-v7a)
  find "$A/build/apk" -name '*.apk' -exec cp {} "$OUT/" \;
  echo "APKs em $OUT"
}

iphone_app() {  # pasta nome
  local A="$1" NOME="$2"
  gh auth status >/dev/null 2>&1 || gh auth login
  local I="$B/ios"; rm -rf "$I"; mkdir -p "$I/.github/workflows"
  cp -r "$A"/*.py "$A/pyproject.toml" "$A/assets" "$I/"
  [ ! -d "$A/ext" ] || cp -r "$A/ext" "$I/"
  cat > "$I/.github/workflows/ios.yml" <<YML
name: ios
on:
  workflow_dispatch:
    inputs:
      runner:
        required: true
        default: macos-26
jobs:
  ipa:
    runs-on: \${{ inputs.runner }}
    timeout-minutes: 60
    steps:
      - uses: actions/checkout@v4
      - uses: actions/setup-python@v5
        with: {python-version: '3.12'}
      - run: pip install "flet[all]==$V"
      - run: xcodebuild -version
      - run: flet build ipa --yes -v --python-version $PYV > "\$RUNNER_TEMP/flet.log" 2>&1 || echo "flet terminou com erro; conferindo se o app foi gerado"
      - name: empacotar
        run: |
          APP=\$(find build -type d -path '*xcarchive/Products/Applications/*.app' | head -n1)
          test -n "\$APP" || { grep -iE -B2 -A4 "error|exception|failed" "\$RUNNER_TEMP/flet.log" | head -n 80; echo "--- fim do log do flet ---"; tail -n 60 "\$RUNNER_TEMP/flet.log"; exit 1; }
          mkdir -p saida/Payload
          cp -R "\$APP" saida/Payload/
          (cd saida && zip -qry $NOME-sem-assinatura.ipa Payload)
      - uses: actions/upload-artifact@v4
        with: {name: ipa, path: saida/*.ipa, retention-days: 1}
YML
  ( cd "$I"
    git init -q -b main; git add -A
    git -c user.name=rrfs -c user.email=rrfs@localhost commit -qm build
    gh auth setup-git
    gh repo view "$REPO" >/dev/null 2>&1 || gh repo create "$REPO" --private
    DONO=$(gh api user -q .login)
    [ "$(gh repo view "$DONO/$REPO" --json isPrivate -q .isPrivate)" = true ] || { echo "$REPO não é privado"; exit 1; }
    git remote add origin "https://github.com/$DONO/$REPO.git"
    git push -qf origin main
    sleep 10
    LOG="$OUT/ios-erro-$NOME.log"; : > "$LOG"
    ultimo_id() { gh run list -R "$DONO/$REPO" -L1 --json databaseId -q '.[0].databaseId'; }
    # RUNNER_IOS=nome força um tipo de Mac; senão tenta um de cada vez
    for MAC in ${RUNNER_IOS:-macos-26 macos-26-intel}; do
      echo ">> Pedindo um Mac: $MAC"
      ANTES=$(ultimo_id)
      gh workflow run ios.yml -R "$DONO/$REPO" -f runner="$MAC"
      ID="$ANTES"
      for _ in $(seq 30); do
        sleep 5; ID=$(ultimo_id)
        [ -n "$ID" ] && [ "$ID" != "$ANTES" ] && break
      done
      [ -n "$ID" ] && [ "$ID" != "$ANTES" ] || { echo "a compilação não começou" | tee -a "$LOG"; exit 1; }
      if gh run watch "$ID" -R "$DONO/$REPO" --exit-status; then
        rm -rf "$B/ipa"; gh run download "$ID" -R "$DONO/$REPO" -n ipa -D "$B/ipa"
        cp "$B"/ipa/*.ipa "$OUT/"; rm -f "$LOG"; exit 0
      fi
      # motivo da falha: anotações do GitHub (existem mesmo sem log) e log dos passos
      PASSOS=0
      echo "=== $MAC · execução $ID ===" >> "$LOG"
      for JOB in $(gh api "repos/$DONO/$REPO/actions/runs/$ID/jobs" -q '.jobs[].id'); do
        gh api "repos/$DONO/$REPO/check-runs/$JOB/annotations" -q '.[].message' | tee -a "$LOG" || true
        PASSOS=$(gh api "repos/$DONO/$REPO/actions/jobs/$JOB" -q '.steps | length')
      done
      # o log só fica disponível quando a execução termina de fato
      for _ in $(seq 60); do
        [ "$(gh run view "$ID" -R "$DONO/$REPO" --json status -q .status)" = completed ] && break
        sleep 5
      done
      gh run view "$ID" -R "$DONO/$REPO" --log-failed 2>&1 | tail -n 150 >> "$LOG" || true
      # se algum passo rodou, o erro é da compilação: não adianta trocar de Mac
      [ "$PASSOS" = 0 ] || break
      echo ">> O GitHub não executou nada neste Mac."
    done
    echo "Falhou. Detalhes em $LOG"; exit 1 )
  echo "IPA do $NOME em $OUT"
}

iphone() { iphone_app "$A" RRFS-Energia; }

case "$ALVO" in android) android;; iphone) iphone; pausar;; tudo) android; iphone; pausar;; esac
