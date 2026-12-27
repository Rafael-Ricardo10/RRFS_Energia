# ☀️ RRFS Energia

**Sistema de gerenciamento de energia solar offgrid para ESP32, com acesso remoto de qualquer lugar do mundo.**

Feito para aproveitar ao máximo a energia gerada em uma casa **100% offgrid** (sem rede da concessionária).

![versão](https://img.shields.io/badge/versão-3.1-blue)
![plataforma](https://img.shields.io/badge/plataforma-ESP32-green)
![cliente](https://img.shields.io/badge/cliente-Linux%20%7C%20Android-orange)

---

## 🆕 Novidades da versão 3.1

- 📱 **Cliente Android** (primeira versão).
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

[Funcionalidades](#-funcionalidades) · [Acesso remoto](#-acesso-remoto) · [Hardware](#-hardware-e-pinagem) · [Firmware](#-instalação-do-firmware) · [Primeiro acesso](#-primeiro-acesso) · [Cliente](#-cliente-desktop) · [Atualizações](#-atualizações) · [Problemas](#-solução-de-problemas) · [Segurança](#-aviso-de-segurança)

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
2. Abra `RRFS_ENERGIA_v3_1/RRFS_ENERGIA_v3_1.ino`. Os arquivos `rrfs_*` aparecem como abas.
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
cd RRFS_Cliente
./install.sh
```

O instalador usa **distrobox** com um container Debian, cria o ambiente virtual em `~/.local/share/RRFS/RRFS_Energia` e um atalho no grupo **RRFS**. Assim o sistema do usuário fica limpo.

Opções: `--sem-autostart`, `--sem-apt`, `--desinstalar`.

1. Em **Conexão e versão**, cole o ID.
2. Na página do ESP32, aceite o código mostrado pelo cliente.

> A pasta `dados/` contém suas chaves. Não a envie para o GitHub.

---

## 📱 Cliente Android

```bash
cd V3.1/RRFS_Mobile
./build_apk.sh
```

Instale o APK, toque em **Colar ID** e aceite o código na página do ESP32. Tem status, fluxo de energia, cargas externas, reserva e atualização do ESP32. As demais configurações ficam no cliente desktop.

## 🔄 Atualizações

O botão **Atualizar** (no cliente ou na página do ESP32) faz o ESP32 baixar a versão mais nova da pasta [`Update_Copilado`](Update_Copilado) por HTTPS. O cliente verifica uma vez por dia e avisa. Nada é instalado sem confirmação.


---

## 🔧 Solução de problemas

| Sintoma | O que fazer |
|---|---|
| BMS não aparece | Feche o app da BMS no celular |
| Cliente não conecta | Confira o ID e se o cliente foi aceito |
| "Aguardando aceite" | Atualize a página do ESP32 e aceite |
| Compilação "Sketch too big" | Use a partição Minimal SPIFFS |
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
