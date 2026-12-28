# ☀️ RRFS Energia

**Sistema de gerenciamento de energia solar offgrid para ESP32, com acesso remoto de qualquer lugar do mundo.**

Feito para aproveitar ao máximo a energia gerada em uma casa **100% offgrid** (sem rede da concessionária).

![versão](https://img.shields.io/badge/versão-3.3-blue)
![plataforma](https://img.shields.io/badge/plataforma-ESP32-green)
![cliente](https://img.shields.io/badge/cliente-Linux%20%7C%20Android%20%7C%20iPhone-orange)

---

## 🆕 Novidades da versão 3.3

> **Versões atuais:** firmware do ESP32 **3.3** · cliente desktop e app mobile **3.2**.

- 🌙 **Calibração automática do zero** do sensor do painel durante a noite.

## Novidades da versão 3.2

- 📱 **App para Android e iPhone** com as mesmas telas e comandos do cliente desktop.
- 🎯 Leitura do painel corrigida para **controladores PWM** em corrente baixa.
- 🔀 Setas do fluxo de energia **animadas**, com a porcentagem de cada item.
- 💬 Aviso correto quando o ESP32 já está atualizado.

## Novidades da versão 3.1

- 📱 Primeira versão do cliente Android.
- 🔀 **Fluxo de energia** animado por setas e Ah restantes na bateria.
- 📝 A descrição da atualização aparece antes de confirmar.
- 📌 O ESP32 recusa atualização com pinos diferentes dos seus.
- 🐛 Corrigido o erro 404 ao atualizar o cliente.

## Novidades da versão 3.0

- 🌍 **Acesso remoto** pela rede Tox, sem abrir porta no roteador e sem computador servidor.
- 🖥️ **Cliente desktop** em Python, com todos os status e controles, na bandeja do sistema.
- 🔐 **Segunda camada de criptografia** e aprovação de cada cliente.
- 🏠 **Conexão direta na rede local**, mesmo sem internet.
- 🚀 **Atualização pelo GitHub** com um botão.
- 🔌 **Inversor único**, sempre ligado e monitorado.
- 🌐 A página do ESP32 ficou só para configuração; o painel completo está no cliente.

---

## 📑 Índice

[Funcionalidades](#-funcionalidades) · [Acesso remoto](#-acesso-remoto) · [Hardware](#-hardware-e-pinagem) · [Firmware](#-instalação-do-firmware) · [Primeiro acesso](#-primeiro-acesso) · [Cliente desktop](#-cliente-desktop) · [App mobile](#-app-mobile-android-e-iphone) · [Atualizações](#-atualizações) · [Problemas](#-solução-de-problemas) · [Segurança](#-aviso-de-segurança)

---

## ✨ Funcionalidades

- 🔋 **Reserva de bateria configurável** (0 a 50%).
- 🛡️ **Proteção por carga (SOC):** ao chegar na reserva desliga o inversor e as cargas; religa com 5% de folga.
- 📅 **Planejador de energia:** compara consumo e geração prevista e corta cargas antes de faltar.
- 🌤️ **Previsão solar** com a API Open-Meteo, comparando 8 modelos meteorológicos.
- 🧠 **Padrões de consumo:** aprende os consumos temporários e seus horários.
- 💡 **Três cargas externas:** claridade, jardim e fonte/aquário.
- ❤️‍🩹 **Saúde da bateria:** resistência interna e capacidade ao longo do tempo.
- 📈 **Histórico de 30 dias**, hora a hora.
- 🎯 **Calibração automática** do sensor do painel e detecção de relé invertido.
- 🌙 **Zero noturno:** se o painel mostrar corrente à noite, o sistema corrige o zero do sensor. Só age 3 horas longe de qualquer radiação solar prevista, sem a bateria carregando.
- 🔌 **Diagnóstico do inversor** pelo sinal AC, com religamento.

### Comportamento do inversor ao reiniciar

O inversor liga logo no início e permanece ligado até a BMS informar o nível da bateria. Isso evita que a energia da casa (e o roteador) pisque.

---

## 🌍 Acesso remoto

```
Cliente  <── rede local (direto) ──>  ESP32
Cliente  <── relay TCP do Tox (internet) ──>  ESP32
```

- Na mesma rede, o cliente encontra o ESP32 sozinho (UDP 33501) e conecta direto (TCP 33500).
- Fora de casa, os dois se encontram em um **relay público do Tox**.
- Cada ESP32 gera a própria identidade. Nenhuma chave vai no código publicado.
- Cada cliente novo precisa ser **aceito na página do ESP32**. Até 10 cadastrados e 2 conectados ao mesmo tempo.
- O status envia apenas o que mudou, e o restante só quando difere do cache.

### 🧩 Bibliotecas novas deste projeto

Para o ESP32 comum (sem PSRAM) conseguir usar a rede Tox, foram criadas bibliotecas próprias:

| Arquivo | O que faz |
|---|---|
| `rrfs_tox.h` / `rrfs_tox.cpp` | Cliente reduzido do relay TCP do Tox, segunda camada de criptografia e conexão local |
| `rrfs_relays.h` | Lista de relays públicos usados |

**Importante:** não é o toxcore completo. Não há DHT, UDP do Tox nem compatibilidade com qTox e outros clientes. Funciona com o cliente deste projeto.

### 🔐 Segurança

- Segunda camada: X25519, ChaCha20-Poly1305 e HKDF-SHA512, com chave compartilhada de 256 bits.
- O **ID do sistema é uma senha**: não publique fotos nem cópias dele.
- O relay não lê o conteúdo, mas vê endereço IP, horários e volume de dados.
- Os relays são mantidos por voluntários e podem cair.
- Este protocolo **não passou por auditoria** independente.

---

## 🧰 Hardware e pinagem

- ESP32 DevKit (não precisa de PSRAM)
- Bateria com **BMS Bluetooth** JBD / LanmaoBMS
- Um inversor
- Módulo de relé de 4 canais
- Sensor de corrente do painel com saída analógica
- Divisor de tensão para o sinal AC do inversor
- Fonte 5 V estável, fusíveis, disjuntores e DPS

| GPIO | Função |
|---|---|
| 34 | Sensor de corrente do painel |
| 35 | Sinal AC do inversor |
| 26 | Relé do inversor |
| 33 | Relé da iluminação de claridade |
| 32 | Relé da iluminação do jardim |
| 27 | Relé da fonte / aquário |
| 2 | LED azul |
| 0 | Botão BOOT (10 s = reset de fábrica) |

> ⚠️ Os pinos trabalham com **3,3 V**. Nunca ligue 127/220 V direto no ESP32.

---

## 📥 Instalação do firmware

1. Arduino IDE com o núcleo **ESP32 3.x** e a biblioteca **NimBLE-Arduino 2.x**.
2. Abra `V3.3/RRFS_ENERGIA_v3_3/RRFS_ENERGIA_v3_3.ino`. Os arquivos `rrfs_*` aparecem como abas.
3. Placa **ESP32 Dev Module**.
4. Partição **Minimal SPIFFS (1.9MB APP with OTA)**. É obrigatória.
5. Compile e grave.

> Trocar o esquema de partição pode apagar o histórico salvo.

---

## 🚀 Primeiro acesso

1. Conecte na rede **RRFS Energia** e abra **http://10.0.0.1**
2. Crie usuário e senha e siga o assistente (BMS, banco, calibração, relés e Wi-Fi).
3. Na página inicial do ESP32, copie o **ID do sistema** para o cliente.

Sem roteador, o ESP32 cria a própria rede e continua controlando o sistema. Sem internet não há relógio automático nem previsão solar.

---

## 🖥️ Cliente desktop

Para Debian e derivados, desenvolvido para KDE Plasma (Xorg e Wayland).

```bash
cd V3.2/RRFS_Cliente
./install.sh
```

O instalador usa **distrobox** com um container Debian, cria o ambiente virtual em `~/.local/share/RRFS/RRFS_Energia` e um atalho no grupo **RRFS**. Assim o sistema do usuário fica limpo.

Opções: `--sem-autostart`, `--sem-apt`, `--desinstalar`.

1. Em **Conexão e versão**, cole o ID.
2. Na página do ESP32, aceite o código mostrado pelo cliente.

> A pasta `dados/` contém suas chaves. Não a envie para o GitHub.

---

## 📱 App mobile (Android e iPhone)

O app tem Painel, Bateria e BMS, Controle, Sensores, Previsão, Histórico, Padrões, Saúde, Logs, Sistema e Conexão.

**Não distribuímos APK nem IPA prontos:** cada usuário compila o próprio app.

### 1. Instalar as dependências no Debian

Use um usuário comum com permissão de `sudo`, com internet e alguns GB livres.

```bash
sudo apt update
sudo apt install -y python3 python3-venv git curl unzip xz-utils zip gh
```

Só para iPhone, instale também o suporte ao cabo USB:

```bash
sudo apt install -y usbmuxd libimobiledevice-utils usbutils
```

Para o iPhone você também precisa de uma conta no GitHub (o IPA é compilado em um Mac do GitHub Actions) e de um Apple ID.

### 2. Compilar

Baixe o projeto e execute o script:

```bash
git clone https://github.com/Rafael-Ricardo10/RRFS_Energia.git
cd RRFS_Energia/V3.2/RRFS_Mobile
bash construir_mobile.sh
```

Não rode com `sudo`; o script pede a senha quando precisar. No menu:

| Opção | O que faz |
|---|---|
| 1 | Compila o APK (Android) |
| 2 | Compila o IPA (iPhone) |
| 3 | Compila os dois |
| 4 | Prepara o iPhone no cabo USB |
| 5 | Instala no iPhone um IPA já pronto |

Na primeira compilação do iPhone, o script pede o login no GitHub e cria um repositório privado na **sua** conta. A primeira compilação demora. Os arquivos prontos ficam em `V3.2/RRFS_Mobile/raiz/`.

### Android

1. Copie para o celular o arquivo `.apk` da pasta `raiz/`.
2. Abra o arquivo e permita **instalar apps desconhecidos** quando o Android pedir.

### iPhone

O IPA é publicado **sem assinatura**. Cada usuário o assina com o próprio Apple ID usando o **iloader** (Windows, macOS ou Linux):

- Projeto: https://github.com/nab138/iloader
- Download: https://github.com/nab138/iloader/releases

1. Instale o iloader no computador. No Windows, instale também o iTunes. No Linux, o `usbmuxd`.
2. Use o arquivo `.ipa` da pasta `raiz/`.
3. Ligue o iPhone pelo cabo USB, desbloqueie e toque em **Confiar neste computador**.
4. No iloader, entre com o seu Apple ID, escolha o iPhone e importe o IPA.

#### Ativar o Modo de Desenvolvedor (iOS 16 ou mais novo)

1. Abra **Ajustes → Privacidade e Segurança → Modo de Desenvolvedor**. A opção costuma aparecer só depois de instalar o app.
2. Ative a chave e toque em **Reiniciar**.
3. Depois de reiniciar, desbloqueie o iPhone, confirme em **Ativar** e digite o código.

#### Confiar no seu Apple ID

Se o iPhone mostrar **Desenvolvedor não confiável**, abra **Ajustes → Geral → VPN e Gerenciamento de Dispositivo**, toque no seu Apple ID e em **Confiar**.

> Com Apple ID gratuito, o app vale por **7 dias**; depois, instale de novo pelo iloader. Há também o limite de 3 apps instalados desse modo por aparelho.
>
> O iloader é um projeto de terceiros. Baixe-o somente pelo link oficial acima.

### Primeiro uso do app

1. Na tela **Conexão**, toque em **Colar ID** e depois em **Salvar e conectar**.
2. Na página do ESP32, aceite o código mostrado pelo app.

No iPhone, a busca automática na rede local pode não funcionar; o app continua conectando pelo relay. Permita o acesso à **rede local** quando o iPhone pedir.

## 🔄 Atualizações

| O quê | Como atualizar |
|---|---|
| ESP32 | Botão no cliente desktop, no app ou na página do ESP32. O firmware vai direto do GitHub para o ESP32 |
| Cliente desktop | Botão **Atualizar o cliente** |
| App Android | Baixar o código novo, compilar e instalar o APK |
| App iPhone | Baixar o código novo, compilar e instalar o IPA pelo iloader |

O cliente e o app mostram a descrição da nova versão antes de confirmar. Nada é instalado sem confirmação.

> A partir da 3.1, o ESP32 recusa uma atualização com pinos diferentes dos seus. Nesse caso, baixe o código, ajuste os pinos e grave pelo cabo USB.

---

## 🔧 Solução de problemas

| Sintoma | O que fazer |
|---|---|
| BMS não aparece | Feche o app da BMS no celular |
| Cliente não conecta | Confira o ID e se o cliente foi aceito |
| "Aguardando aceite" | Atualize a página do ESP32 e aceite |
| Compilação "Sketch too big" | Use a partição Minimal SPIFFS |
| iPhone: app não abre | Ative o Modo de Desenvolvedor e confie no seu Apple ID |
| iPhone: app parou depois de uma semana | Reinstale pelo iloader |
| Atualização falhou | Veja a "Última tentativa" na página Atualizar |

---

## 🚧 Próximos projetos

- ⛽ Integração com gerador.

---

## ⚠️ Aviso de segurança

Este projeto envolve alta tensão, corrente elevada e baterias, com risco de choque, incêndio e danos. Instale as proteções, siga as normas e, sem experiência, procure um profissional. **Use por sua conta e risco.**

---

## 🙏 Agradecimento ao projeto Tox

Um agradecimento especial à comunidade do projeto Tox. Por ser open source, o protocolo pôde ser adaptado e usado neste projeto para a comunicação segura entre o cliente e o ESP32.

- 🌍 Site oficial: https://tox.chat
- 💻 Código do protocolo: [github.com/TokTok/c-toxcore](https://github.com/TokTok/c-toxcore)

---

## ❤️ Apoie o projeto

| Forma | Chave |
|---|---|
| **PIX** | `0cd822ec-e5a8-48cb-b17f-a9c4233c7b59` |
| **Bitcoin (BTC)** | `bc1qqz3l07skhpvh4k5dzhcgyh342c76f2y4vmka27` |

## 🤝 Contribuindo

Abra uma **Issue** ou envie um **Pull Request**, informando a versão, o modelo da BMS e os logs.
