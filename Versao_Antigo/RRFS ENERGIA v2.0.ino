/*
 * ════════════════════════════════════════════════════════════════════════════════
 * RRFS ENERGIA v2.0 - SISTEMA DE GERENCIAMENTO DE ENERGIA SOLAR ESP32
 * ════════════════════════════════════════════════════════════════════════════════
 * v2.0: inversor UNICO (sempre ligado, monitorado), sem pedido da casa / Inv.Alta,
 *       calibracao automatica do sensor do painel, deteccao de rele invertido,
 *       3 cargas externas (claridade, jardim, fonte/aquario), caches de calculo.
 *
 * ÍNDICE
 *   01 Includes | 02 Pinos | 03 Constantes | 04 Estruturas | 05 Globais | 06 Protótipos
 *   07 Logs | 08 LED/botão | 09 Relés | 10 ADC/banco | 11 BLE BMS | 12 Sinal AC
 *   13 NTP/tempo | 14 Previsão solar | 15 Histórico | 16 Proteção | 16B Saúde bateria
 *   17 Inversor (máquina) | 18 Padrões de consumo | 21 Planejador | 22 Iluminação/fonte
 *   22B Consumo das cargas | 22C Calibração automática | 23 Controle geral
 *   24 Preferências | 25 WiFi | 26 Utilitários | 27 setup()
 *   (blocos 19 e 20 do v1.0 — excesso/Inv.Alta — foram removidos)
 * ════════════════════════════════════════════════════════════════════════════════
 */

// ═══ BLOCO 01 — INCLUDES ═══
#include <HTTPClient.h>
#include <nvs_flash.h>
#include <esp_task_wdt.h>
#include <time.h>
#include <Arduino.h>
#include <WebServer.h>
#include <Preferences.h>
#include <DNSServer.h>
#include <WiFi.h>
#include <Update.h>
#include <LittleFS.h>
#include <NimBLEDevice.h>
#include <esp_heap_caps.h>

#include "ping/ping_sock.h"
#include "lwip/ip_addr.h"

// ═══ BLOCO 02 — PINOS ═══
#define LED_AZUL               2
#define BOTAO_BOOT             0
#define PIN_SENSOR_PAINEL     34   // sinal do sensor do painel
#define PIN_AC_SINAL_ALTA    35   // sinal AC do inversor (unico)
#define PIN_RELE_INV_ALTA    26   // rele do inversor (unico)
#define PIN_RELE_LAMP_EXT     33   // claridade
#define PIN_RELE_LAMP_JARD    32   // jardim
#define PIN_RELE_FONTE        27   // fonte/aquario

// ═══ BLOCO 03 — CONSTANTES ═══
#define DNS_PORT               53
#define TEMPO_RESET_MS      10000

#define MAX_LOGS              100
#define LOG_MAX_LEN            64
#define LOG_NVS_NS        "rrfs_log"
#define LOG_NVS_MAX            12
#define LOGS_SALVAR_MS      60000UL   // era 10 s (desgaste da NVS)

#define ADC_VREF             3300
#define ADC_BITS             4095

#define PAINEL_OFFSET_MV     2500
#define PAINEL_SENS_MV_A     35.9f
#define FILTRO_RUIDO_A        0.15f
#define BUFFER_CORRENTE        10

#define BMS_SERVICE_UUID  "0000ff00-0000-1000-8000-00805f9b34fb"
#define BMS_RX_UUID       "0000ff01-0000-1000-8000-00805f9b34fb"
#define BMS_TX_UUID       "0000ff02-0000-1000-8000-00805f9b34fb"
#define BLE_RECONECT_MS    15000UL
#define BLE_TIMEOUT_MS      8000UL
#define BLE_LEITURA_MS      1000UL
#define BLE_SCAN_DURACAO_S     5
#define BMS_FILTRO_RUIDO_A  0.1f
#define BMS_DADO_VALIDO_MS 10000UL

// Sinal AC do inversor
#define AC_JANELA_MS            40
#define AC_BUFFER_SUAV           6
#define AC_CONFIRMA_MS         400UL
#define AC_HISTERESE_LIGA_MV    50
#define AC_HISTERESE_DESLIGA_MV 40
#define AC_LIMIAR_MV_DEFAULT   400

// Inversor unico: sem AC por 30 s => pausa curta (relé OFF) e religa. Sem limite de tentativas.
#define ALTA_AGUARDA_AC_MS    30000UL   // apos ligar: espera o AC
#define ALTA_PERDEU_AC_MS     30000UL   // AC sumiu com o inversor ligado
#define ALTA_PAUSA_OFF_MS      5000UL   // pausa com rele OFF antes de religar
#define DIAG_MAX_TENTATIVAS        3     // so detalha no log as 3 primeiras falhas (depois 1 a cada 10)

// Sobra solar (observacao passiva: o planejador e o detector de padroes usam)
#define EXC_SOC_CONF_MANTEM_PCT  98.0f
#define EXC_PAINEL_MIN_A          0.8f
#define EXC_BAT_CARGA_ZERO_A      0.5f
#define EXC_BAT_DESC_ENTRADA_A    0.6f

// Lâmpada externa (claridade)
#define LAMP_EXT_HORA_LIGA      19
#define LAMP_EXT_MIN_LIGA        0
#define LAMP_EXT_HORA_DESLIGA    5
#define LAMP_EXT_MIN_DESLIGA    30
#define LAMP_EXT_CHECK_MS    60000UL

// Cargas externas: 0 claridade | 1 jardim | 2 fonte (24 h)
#define ILUM_N                     3
#define LAMP_JARD_HORA_LIGA        19
#define LAMP_JARD_HORA_DESLIGA     23
#define LAMP_JARD_SOC_EXTRA_PCT    10.0f  // jardim corta com SOC = limiar + 10%
#define LAMP_FONTE_SOC_EXTRA_PCT    5.0f  // fonte corta com SOC = limiar + 5%
#define ILUM_ARQ                "/ilum30.bin"
#define ILUM_ARQ_TMP            "/ilum30.tmp"
#define ILUM_MAGIC              0x494C5532UL   // v2.0: 3 sistemas
#define ILUM_ESTAVEL_A             0.25f
#define ILUM_ESTAB_TIMEOUT_MS   180000UL
#define ILUM_ASSENTA_MS          2500UL
#define ILUM_MEDE_MS             6000UL
#define ILUM_RETORNO_MS          3000UL
#define ILUM_MIN_DELTA_A           0.10f
#define ILUM_CAL_DIAS                 7
#define ILUM_ADIA_MS            600000UL
#define ILUM_RETRY_INVALIDO_MS 21600000UL

// Calibracao automatica do sensor do painel
#define CAL_ASSENTA_MS          5000UL    // bateria >= minimo estavel por 5 s
#define CAL_SETTLE_MS           5000UL    // apos aplicar offset: espera o filtro encher antes de medir
#define CAL_IB_MIN_A               0.5f
#define CAL_VERIFICA_MS        30000UL    // janela de confirmacao
#define CAL_TOL_ABS_A              0.20f
#define CAL_TOL_REL                0.05f
#define CAL_MAX_TENTATIVAS         3
#define CAL_SEM_SOL_MAX_MS    600000UL
#define CAL_AC_QUEDA_MS         4000UL    // AC ausente por 4 s = inversor realmente desligou
#define CAL_AC_TIMEOUT_MS       8000UL    // AC ainda presente apos 8 s com rele OFF = rele invertido
#define TESTE_RELE_MS           7000UL

// Timers gerais
#define INTERVALO_LEITURA_MS   500UL
#define INTERVALO_CONTROLE_MS 1000UL
#define INTERVALO_NTP_MS    3600000UL
#define INTERVALO_PREVISAO_MS 3600000UL
#define WIFI_RECON_INTERVALO  15000UL
#define WIFI_RECON_TIMEOUT     8000UL
#define WIFI_CHECK_INTERVALO   5000UL
#define WIFI_MAX_FALHAS            3

// Histórico
#define HIST_DIAS              30
#define HIST_HORAS             24
#define HIST_KEY_VER           28
#define HIST_SNAP_PONTOS       60

// Previsão solar
#define PREV_DIAS               7
#define PREV_TOTAL_HORAS      168
#define PREV_FATOR_INICIAL      0.80f
#define PREV_CTRL_EFIC          0.95f
#define PREV_RAD_CORTE         40.0f
#define PREV_RAD_PLENA        300.0f
#define PREV_SOC_LIMITE        92.0f
#define PREV_PESO_SUPERESTIMA   1.00f
#define PREV_PESO_SUBESTIMA     0.35f
#define PREV_ALFA_ALTA         0.20f
#define PREV_USAR_INCLINADO        0
#define PREV_MODELOS               8
#define PREV_HEAP_MIN_MULTI    28000

#define NTP_SERVER1       "pool.ntp.org"
#define NTP_SERVER2       "time.google.com"

#define BLE_LISTA_MAX      20
#define BLE_SCAN_LISTA_S    8

#define PROT_HISTERESE_PCT 5.0f

#define WIFI_EMERG_RETRY_MS   60000UL
#define WIFI_EMERG_JANELA_MS  20000UL
#define WIFI_AP_APOS_MS       20000UL

// Planejador
#define PLANO_HORIZONTE_H        36
#define PLANO_INTERVALO_MS     5000UL
#define PLANO_CONFIRMA_BLOQ_MS 300000UL
#define PLANO_CONFIRMA_LIB_MS  600000UL
#define PLANO_FATOR_GERACAO     0.95f
#define PLANO_MARGEM_PCT        3.0f
#define PLANO_MARGEM_LIB_PCT    3.0f
#define LAMP_HISTERESE_PCT      5.0f

// Padrões de consumo
#define PAD_ARQ              "/pad30.bin"
#define PAD_ARQ_TMP          "/pad30.tmp"
#define PAD_MAGIC            0x50414433UL
#define PAD_EV_DIA_MAX            20
#define PAD_CLUSTERS               8
#define PAD_MIN_THR_A           1.0f
#define PAD_K_DEV               3.5f
#define PAD_CONF_S                 6
#define PAD_FIM_S                  8
#define PAD_MIN_DUR_S              8
#define PAD_MIN_MEDIA_A         0.8f
#define PAD_MAX_EVENTO_S     10800UL   // v2.0: 3 h (sem Inv.Alta, carga nova permanente vira base)
#define PAD_TAU_BASE_S        300.0f
#define PAD_IGNORA_MS        75000UL
#define PAD_DIAS_PESO           0.92f
#define PAD_PORDIA_MIN          0.08f
#define PAD_MIN_HORAS_APR         24
#define PAD_COB_MIN_S        1800.0f
#define PAD_SNAP_MS            30000UL

// Sessão de login por cookie
#define SESSAO_MAX         4
#define SESSAO_TIMEOUT_MS  43200000UL

// Saúde da bateria
#define SAUDE_NS              "rrfs_saude"
#define SAUDE_N_CAP               12
#define SAUDE_N_RI                 8
#define SAUDE_N_RI_DIA            30
#define SAUDE_JAN_MIN_PCT         20
#define SAUDE_SOC_MIN             10
#define SAUDE_SOC_MAX             96
#define SAUDE_SOC_SALTO_MAX        3
#define SAUDE_JAN_MAX_MS   86400000UL
#define SAUDE_DT_MAX_MS        3000UL
#define SAUDE_FRAME_MAX_MS     6000UL
#define RI_MIN_DI                8.0f
#define RI_ESTAVEL_A             1.5f
#define RI_FRAME_GAP_MS        4500UL
#define RI_MIN_MOHM              0.5f
#define RI_MAX_MOHM            300.0f

// diferenca entre amostras consecutivas (separa ruido de variacao real do sol).
#define PNL_JAN            24      // amostras da media movel (x 500 ms)
#define PNL_AMOSTRAS       32      // leituras do ADC por ciclo
#define PNL_STEP_MIN_MV   120.0f   // desvio minimo p/ considerar degrau/pico
#define PNL_STEP_K          6.0f   // ... ou 6x o ruido, o que for maior
#define PNL_STEP_N            3    // leituras seguidas p/ confirmar degrau
#define PNL_RUIDO_ALFA     0.05f

// WiFi AP padrão
const char*     AP_SSID = "RRFS Energia";
const IPAddress AP_IP  (10, 0, 0, 1);
const IPAddress AP_GW  (10, 0, 0, 1);
const IPAddress AP_MASK(255, 255, 255, 0);

static const char* const PREV_MODELO_ID[PREV_MODELOS] = {
    "ecmwf_ifs025", "gfs_seamless", "icon_seamless", "gem_seamless",
    "meteofrance_seamless", "jma_seamless", "ukmo_seamless", "cma_grapes_global"
};

// ═══ BLOCO 04 — ESTRUTURAS ═══
struct ConfigBanco { uint8_t nS, nP, modo; bool configurado; };

struct DadosBMS {
    float corrente, tensao, temperatura, soc;
    uint16_t ciclos;
    bool valido;
    unsigned long tUltimaDado;
    float capacidadeAh;
};

struct DadosBanco {
    float tensaoTotal, correnteTotal, potencia, socPct;
    uint16_t ciclos;
    float capacidadeTotal;
};

struct ConfigProtecao { float reservaPct; bool ativa; };

enum EstadoBLE { BLE_DESCONECTADO = 0, BLE_ESCANEANDO, BLE_CONECTANDO, BLE_CONECTADO, BLE_FALHA };

struct BleItem { char mac[18]; char nome[24]; int rssi; bool jbd; };
struct ConfigBMS { char macAddress[18]; bool configurada; };

struct EstadoBLECtrl {
    EstadoBLE     estado;
    unsigned long tUltimoTentativa, tUltimaLeitura, tConectando;
    bool          notificacaoAtiva;
    uint8_t       falhasConsec;
    uint8_t       bufferRX[64];
    uint8_t       bufferLen;
};

struct CalibSensor { int offsetMV; float sensMvA; bool calibrado; };
struct BufferCorr { float amostras[BUFFER_CORRENTE]; uint8_t indice, total; };

struct DadosSensores {
    float correntePainel, correnteBateria, correnteCasa;
    float potenciaPainel, potenciaBateria, potenciaCasa;
    float tensaoBanco, temperaturaBMS, socBMS;
    uint16_t ciclosBMS;
    float capacidadeBanco;
    int   sinalPainel_mV;
};

// v2.0: reles = inversor, claridade, jardim, fonte
struct EstadoReles { bool lampExt, invBaixa, lampJardim, fonte; };
struct ConfigInversores { bool invertReleInvBaixa, invertReleLampExt, invertReleLampJardim, invertReleFonte; };

struct SinalAC {
    float         mediaMV;
    bool          presente, aguardandoLigar, aguardandoDesligar;
    unsigned long tInicioConfirma;
};

enum EstadoBaixa { INV_A_DESLIGADO = 0, INV_A_LIGADO, INV_A_DIAG_AGUARDA, INV_A_DIAG_OFF };

struct MaquinaBaixa {
    EstadoBaixa    estado;
    unsigned long tInicioEstado;
    uint8_t       tentativas;
    uint16_t      totalLigadas, totalFalhas;
};

// Histórico
struct RegistroHora { float painelAh, casaAh, batCargAh, batDescAh; };

struct RegistroDia {
    uint16_t     ano;
    uint8_t      mes, dia;
    bool         valido;
    RegistroHora horas[HIST_HORAS];
    float totalPainelAh, totalCasaAh, totalBatCargAh, totalBatDescAh;
};

struct ContadoresGlobais { float painelAh, casaAh, batCargAh, batDescAh; };

struct AcumHora {
    float         painelAh, casaAh, batCargAh, batDescAh;
    uint8_t       horaAtual, diaAtual, mesAtual;
    uint16_t      anoAtual;
    unsigned long ultimoAcum;
};

struct ConfigTempo {
    int  fusoHoras, fusoMinutos;
    bool ntpAtivo, sincronizado;
    int  manualAnno, manualMes, manualDia, manualHora, manualMin;
};

// Previsão solar
struct ConfigPrevisao {
    bool  ativa;
    float latitude, longitude, painelKW, fatorCalib;
    bool  configurada;
    float controladorA;
};

struct DadosPrevisao {
    bool          valido;
    bool          modoUnico;
    bool          modeloOk[PREV_MODELOS];
    uint16_t      radModelo[PREV_MODELOS][PREV_TOTAL_HORAS];
    float         ahPrevisto[PREV_TOTAL_HORAS];
    float         ahDia[PREV_DIAS];
    unsigned long tAtualizacao;
    int           horaBase, diaBase, mesBase, anoBase;
};

struct EstatModelos {
    float    err[PREV_MODELOS];
    float    prev[PREV_MODELOS];
    uint16_t n[PREV_MODELOS];
    float    peso[PREV_MODELOS];
};

struct ConfigLimiaresSinal { int limiarAcMV; };
struct ConfigLimiares { float pctLampExt; };

struct EstimativaTempo {
    bool  valido;
    int   horas, minutos;
    bool  carregando;
    float taxaA, ahDisp, ahFalta;
    bool  naReserva;
};

// Planejador
struct SimPlano {
    float nivelMin;
    int   idxMin, idxFalta;
    float cons, ger;
    int   fimH, fimD, faltaH, faltaD;
    int   idxExc, excH, excD;
};

struct PlanoEnergia {
    int   verConf;      // -2 protecao, -1 sem dados, 0 ok, 1 algo desligado basta, 2 economizar
    int   verPend;
    int   semMotivo;    // 1 previsao, 2 BMS, 3 relogio, 4 consumo, 5 padroes
    bool  lampBloqueada;
    bool  usaHistorico;
    bool  usaPadroes;
    bool  consIniciado;
    bool  sobraSolar;
    float consBase;
    float consLenta;
    float lampA;        // A da claridade
    float jardA;        // A do jardim
    float fonteA;       // A da fonte
    bool  jardBloqueada;
    bool  fonteBloqueada;
    uint8_t nivelConf, nivelPend;  // 0 ok | 1 jardim off | 2 +fonte off | 3 +claridade off | 4 economizar
    float perfil[24];
    bool  perfilOk[24];
    float baseP[24];
    bool  baseOk[24];
    float evAbs[72];
    float evRestAh;
    int   horaPico;
    float picoA;
    uint8_t horaPerfil;
    SimPlano com, sem;
    float margemAh, reducaoA, reducaoW;
    unsigned long tPend, analisandoAte;
};

struct EstatPrev {
    float    err = 0, prev = 0, real = 0;
    uint16_t n = 0;
    float    hErr = 0, hPrev = 0, hReal = 0;
    uint16_t hN = 0;
    uint8_t  dia = 0;
    uint8_t  horaAv = 255;
    bool     limitado = false;
    bool     pular = true;
    bool     carregado = false;
};

struct SessaoLogin {
    operator bool() const;
    SessaoLogin& operator=(bool v);
};

struct DiaCompacto {
    uint16_t ano;
    uint8_t  mes, dia, valido;
    uint16_t h[HIST_HORAS][4];
};

// Padrões de consumo
struct EvPadrao {
    uint16_t iniMin;
    uint16_t durS;
    uint16_t mediaDA;    // A x 10 acima da base
    uint8_t  picoA;
    uint8_t  solarPct;
};

struct DiaPadroes {
    uint16_t ano;
    uint8_t  mes, dia;
    uint8_t  n;
    uint8_t  flut;
    uint8_t  perdidos;
    uint32_t cob;
    uint8_t  base[24];
    uint8_t  sob[24];
    EvPadrao ev[PAD_EV_DIA_MAX];
};

struct ClusterPad {
    bool   valido;
    float  cA, cDur, eAh, wSum;
    float  porDia;
    float  solarPct;
    float  picoA;
    float  hist[24];
    float  rate[24];
    float  restHoje;
    uint8_t feitos;
};

// Detector em tempo real (base estavel + eventos). v2.0: deteccao direta, sem Inv.Alta.
struct DetPad {
    bool          iniciado;
    float         xs, base, dev, curta;
    bool          emEvento;
    unsigned long tIni, tSub, tAbaixo, tUlt;
    float         somaAs, pico, solarAs;
    uint16_t      iniMin;
    unsigned long ignoraAte;
    bool          fimIgnora, medLamp, lampLigou, refOk, invAnt;
    float         baseAntes, ref;
    uint8_t       hHora;
    float         hSoma;
    uint16_t      hN;
    bool          sobraAnt;
    float         sobAh;
    float         hAtivoS;
    uint16_t      hAno;
    uint8_t       hMes, hDia, hSlot;
    bool          hSlotOk;
    unsigned long tDesv;
    uint8_t       lmAnt;      // mascara das cargas externas (bit0 clar, bit1 jard, bit2 fonte)
    uint8_t       medQual;    // carga do degrau (0 claridade, 1 jardim, 2 fonte)
};

// Saúde da bateria
struct CapMed { uint16_t ano; uint8_t mes, dia; int8_t delta; float cap, nom; };
struct RiDia  { uint16_t ano; uint8_t mes, dia; float mohm; };

struct SaudeSalva {
    uint8_t  ver, nCap, nDia, riN, riIdx;
    bool     riBaseOk;
    uint16_t riTotal;
    float    riBase;
    float    nomManual;
    float    riRing[SAUDE_N_RI];
    CapMed   cap[SAUDE_N_CAP];
    RiDia    dia[SAUDE_N_RI_DIA];
};

struct SaudeRun {
    bool          janAtiva;
    int           socIni, socAnt;
    float         ahNet;
    unsigned long tIni, tUlt;
    unsigned long tUltFrame, t1;
    float         i1, v1, i2, v2;
    uint8_t       nFr, estRi;
    float         preI, preV, posI, posV;
    bool          sujo;
    unsigned long tSalvo;
};

// Cargas externas
struct ConfigIlum { bool claridade, jardim, fonte; uint8_t jardDesligaH; uint16_t clarDesligaMin; };  // minutos desde 00:00

struct IlumCtrl {
    float         A[ILUM_N];
    uint8_t       nMed[ILUM_N];
    int32_t       calDia[ILUM_N];
    uint8_t       strikes[ILUM_N];
    bool          forcar[ILUM_N];
    unsigned long tRetry[ILUM_N];
    unsigned long tProx;
    uint8_t       estado;        // 0 ocioso 1 espera estavel 2 aplica 3 assenta 4 mede 6 retorno
    uint8_t       mask;          // cargas que faltam medir (bit k)
    int8_t        k;
    bool          origOn, aplicado;
    unsigned long tEst, tFase;
    float         fr[4];
    uint8_t       nFr, nAm;
    float         base, soma;
};

struct IlumDia {
    uint16_t ano;
    uint8_t  mes, dia;
    uint16_t minOn[ILUM_N];
    uint16_t ahX100[ILUM_N];
    uint8_t  medA10[ILUM_N];
};

// Calibracao automatica do sensor do painel
struct CalibAuto {
    uint8_t       fase;          // 0 ocioso | 1 desligando inversor | 2 aguardando corrente | 3 confirmando | 4 OK | 5 falhou
    uint8_t       tentativa;
    bool          flipPendente, invOriginal, releInvertido;
    unsigned long tFase, tIni;
    float         somaIp, somaIb, somaMv;
    uint16_t      n;
    float         erro;
    char          msg[72];
};

// Calibração do Sensor do Painel
struct FiltroPainel {
    float   v[PNL_JAN];
    uint8_t idx, n, degrau;
    float   media, ruidoMv, ultimo;
    float   seed[PNL_STEP_N];
    bool    iniciado;
};

// Resultado da ultima calibracao (persistido na NVS, namespace "rrfs_cal")
struct CalResultado {
    bool          existe;   // ha resultado salvo
    bool          ok;       // calibracao concluida com sucesso
    float         err;      // erro final (A)
    float         ruido;    // ruido medido (mV)
    int           off;      // offset aplicado (mV)
    uint32_t      ts;       // timestamp (epoch) do resultado
    char          msg[72];  // mensagem (mesmo tamanho de CalibAuto.msg)
};

// ═══ BLOCO 05 — VARIÁVEIS GLOBAIS ═══
PlanoEnergia plano;
EstatPrev    estPrev;
EstatModelos estMod;
SessaoLogin  logado;

WebServer   server(80);
Preferences prefs;
DNSServer   dnsServer;

bool modoAP = false;

unsigned long ultimoBlink = 0;
bool ledState = false, blinkAtivo = true;
unsigned long botaoPressionadoEm = 0;
bool botaoSegurando = false;

char     logs[MAX_LOGS][LOG_MAX_LEN];
uint16_t totalLogs = 0;
uint8_t  logIndex = 0;
bool     logsCarregados = false;
char     tempBuf[256];

ConfigBanco banco = {1, 1, 1, false};
DadosBMS dadosBMS = {0.0f, 0.0f, 25.0f, 0.0f, 0, false, 0, 0.0f};
DadosBanco dadosBanco = {0.0f, 0.0f, 0.0f, 0.0f, 0, 0.0f};

ConfigBMS     cfgBMS   = {"", false};
EstadoBLECtrl ctrlBLE  = {BLE_DESCONECTADO, 0, 0, 0, false, 0, {0}, 0};
BLEClient*                bleClient      = nullptr;
BLERemoteService*         bleService     = nullptr;
BLERemoteCharacteristic*  bleCharRX      = nullptr;
BLERemoteCharacteristic*  bleCharTX2     = nullptr;
BLERemoteCharacteristic*  bleCharTX      = nullptr;
BLERemoteCharacteristic*  bleCharRX2     = nullptr;
BLEScan*                  bleScan        = nullptr;
bool                      bleEncontrou   = false;
volatile uint16_t bleVistos = 0;
BLEAdvertisedDevice*      bleDispositivo = nullptr;
BleItem       bleLista[BLE_LISTA_MAX];
volatile uint8_t bleListaN        = 0;
volatile bool    bleScanSolicitado = false;
volatile bool    bleScanAtivo      = false;
volatile bool    bleModoLista      = false;
bool             bleIniciado       = false;
bool             bleTxResposta     = false;
volatile uint32_t bleRxTotal    = 0;
volatile bool     bleRxPend     = false;
uint8_t           bleRxDump[20];
volatile uint8_t  bleRxDumpLen  = 0;
uint8_t           bleRxLogRest  = 0;
bool              bleTxAmbos    = false;
unsigned long     bleTesteAte   = 0;
bool              bleManualOff  = false;

DadosSensores sensores   = {0};
CalibSensor   calibPainel;
BufferCorr    bufPainel   = {{0}, 0, 0};
BufferCorr    bufBateria  = {{0}, 0, 0};

EstadoReles      estados = {false, false, false, false};
ConfigInversores cfgInv  = {false, false, false, false};

SinalAC acBaixa = {0.0f, false, false, false, 0};

MaquinaBaixa maqBaixa = {INV_A_DESLIGADO, 0, 0, 0, 0};

ConfigLimiaresSinal limiarSinal = {AC_LIMIAR_MV_DEFAULT};
ConfigLimiares limiares = {20.0f};

unsigned long ultimaLeitura = 0, ultimoControle = 0, ultimoContagem = 0, ultimoLampCheck = 0;

ConfigTempo   cfgTempo   = {-3, 0, false, false, 2024, 1, 1, 0, 0};
unsigned long tUltimoNTP = 0;
bool          ntpSincronizado = false;
unsigned long tManualBase = 0;           // v2.0: hora manual avanca com millis()

ConfigPrevisao cfgPrevisao    = {false, 0, 0, 1.0f, 1.0f, false};
DadosPrevisao  previsao       = {false};
unsigned long  tUltimaPrevisao = 0;

String        gWifiSSID, gWifiPASS, gWifiIP, gWifiGW, gWifiMASK, gWifiDNS;
unsigned long tUltimoCheckWifi = 0, tUltimoReconWifi = 0, tUltimaReconWifi2 = 0;
uint8_t       wifiFalhasConsec = 0;
bool          wifiReconectando = false;
unsigned long tInicioRecon     = 0;

RegistroDia       histDiaAtual;
uint16_t          histIndiceAtual = 0, histTotalDias = 0;
ContadoresGlobais contadores = {0, 0, 0, 0};
AcumHora          acum       = {0, 0, 0, 0, 255, 0, 0, 0, 0};
float   histCorrPainel[HIST_SNAP_PONTOS] = {0};
float   histCorrCasa  [HIST_SNAP_PONTOS] = {0};
float   histCorrBat   [HIST_SNAP_PONTOS] = {0};
uint8_t histSnapIdx   = 0;
bool    histSnapFull  = false;
unsigned long ultimoHistSnap = 0;
uint8_t  diaCache = 0, mesCache = 0;
uint16_t anoCache = 0;
unsigned long ultimaAtualizacaoDia = 0;

DiaPadroes padHist[HIST_DIAS];
ClusterPad padCl[PAD_CLUSTERS];
uint8_t    padNCl   = 0;
uint8_t    padDias  = 0;
bool       padFsOk  = false;
bool       padSujo  = false;
DetPad     pad      = {};

bool          modoTeste       = false;
unsigned long tInicioTeste    = 0;
unsigned long TIMEOUT_TESTE_MS = 30000UL;
int8_t        reTesteK        = -1;       // rele em teste (0 inv, 1 clar, 2 jard, 3 fonte)

unsigned long tInicioSistema      = 0;
bool          sistemaEstabilizado = false;

ConfigProtecao protecao = {15.0f, false};

bool otaAtivo = false, otaOk = false, otaErro = false;
unsigned long tOtaUltimo = 0;
bool otaPrepSolicitado = false, otaPronto = false, otaUploadIniciado = false;

static portMUX_TYPE logMux = portMUX_INITIALIZER_UNLOCKED;
uint16_t logSalvoTotal = 0;

unsigned long tUltimoRetryEmerg     = 0;
bool          emergTentandoWifi     = false;
unsigned long tWifiPerdido = 0;
unsigned long tInicioEmergTentativa = 0;

SaudeSalva saude;
SaudeRun   saudeR;

uint16_t   padHorasCob = 0;

CalibAuto  cal;                          // zerado em calibIniciar()
bool       releInvAutoCorrigido = false; // calibracao detectou rele do inversor invertido

static bool credCache = false, wifiCfgCache = false;   // cache dos flags da NVS

static uint16_t ahParaU16(float v) {
    if (v < 0.0f) v = 0.0f;
    v *= 100.0f;
    if (v > 65535.0f) v = 65535.0f;
    return (uint16_t)(v + 0.5f);
}

// Sessão de login por cookie
static char          sessTok[SESSAO_MAX][33];
static unsigned long sessUso[SESSAO_MAX];

static bool lerCookieSessao(char* out, size_t n) {
    out[0] = '\0';
    if (!server.hasHeader("Cookie")) return false;
    String ck = server.header("Cookie");
    int p = ck.indexOf("RRFS_SID=");
    if (p < 0) return false;
    p += 9;
    int e = ck.indexOf(';', p);
    String v = (e < 0) ? ck.substring(p) : ck.substring(p, e);
    v.trim();
    if (v.length() != 32) return false;
    strncpy(out, v.c_str(), n - 1);
    out[n - 1] = '\0';
    return true;
}

SessaoLogin::operator bool() const {
    char tok[33];
    if (!lerCookieSessao(tok, sizeof(tok))) return false;
    unsigned long agora = millis();
    for (int i = 0; i < SESSAO_MAX; i++) {
        if (sessTok[i][0] && strcmp(sessTok[i], tok) == 0) {
            if (agora - sessUso[i] > SESSAO_TIMEOUT_MS) { sessTok[i][0] = '\0'; return false; }
            sessUso[i] = agora;
            return true;
        }
    }
    return false;
}

SessaoLogin& SessaoLogin::operator=(bool v) {
    if (v) {
        uint32_t r[4];
        for (int i = 0; i < 4; i++) r[i] = esp_random();
        char tok[33];
        snprintf(tok, sizeof(tok), "%08x%08x%08x%08x",
                 (unsigned)r[0], (unsigned)r[1], (unsigned)r[2], (unsigned)r[3]);
        unsigned long agora = millis();
        int slot = -1; unsigned long maiorIdade = 0;
        for (int i = 0; i < SESSAO_MAX; i++) {
            if (!sessTok[i][0]) { slot = i; break; }
            unsigned long idade = agora - sessUso[i];
            if (slot < 0 || idade > maiorIdade) { slot = i; maiorIdade = idade; }
        }
        strncpy(sessTok[slot], tok, 32);
        sessTok[slot][32] = '\0';
        sessUso[slot] = agora;
        server.sendHeader("Set-Cookie", String("RRFS_SID=") + tok + "; Path=/; HttpOnly; SameSite=Lax");
    } else {
        char tok[33];
        if (lerCookieSessao(tok, sizeof(tok))) {
            for (int i = 0; i < SESSAO_MAX; i++)
                if (sessTok[i][0] && strcmp(sessTok[i], tok) == 0) sessTok[i][0] = '\0';
        }
        server.sendHeader("Set-Cookie", "RRFS_SID=; Path=/; Max-Age=0");
    }
    return *this;
}

// Cargas externas
ConfigIlum ilumCfg = {true, false, false, LAMP_JARD_HORA_DESLIGA, LAMP_EXT_HORA_DESLIGA * 60 + LAMP_EXT_MIN_DESLIGA};
IlumCtrl   ilum;
IlumDia    ilumHist[HIST_DIAS];
bool       ilumSujo = false;

// ═══ BLOCO 06 — PROTÓTIPOS ═══
void adicionarLog(const char* msg);
void logRAM();
void carregarLogsPersistentes();
void salvarLogNVS(uint8_t pos, const char* msg);
void salvarLogsPendentes(bool forcar = false);

void setupLED(); void atualizarLED(); void ledBlink(); void ledFixo(bool v);
void setupBotao(); void verificarReset();

void setupReles(); void releAplicarTodos(); void releSetK(int k, bool on);
void ligarInvBaixa(); void desligarInvBaixa();
void ligarLampExt();  void desligarLampExt();
void ligarLampJardim(); void desligarLampJardim();
void ligarFonte();    void desligarFonte();

int   lerADC(uint8_t pin);
float adicionarAmostraCorr(BufferCorr& buf, float nova);
float lerCorrentePainel();
void  calcularDadosBanco();
void  lerSensores();

void   salvarConfigBMS(); void carregarConfigBMS();
void   salvarConfigBanco(); void carregarConfigBanco();
bool   parsearDadosBMS(const uint8_t* data, size_t len);
void   bleNotifyCallback(BLERemoteCharacteristic* pChar, uint8_t* pData, size_t length, bool isNotify);
void   conectarBMS(); void desconectarBMS(); void gerenciarBLE();
bool   bleSolicitarDados();
const char* statusBLEStr();
void   bleIniciar();
void   executarScanLista();
static bool bleDescobrirCaracteristicas();
static void bleRegistrar(BLERemoteCharacteristic* ch);

void processarSinaisAnalogicos();
bool acBaixaPresente();

void sincronizarNTP();
bool obterTempoAtual(struct tm& t);
String formatarDataHora(); String formatarHora();
void salvarConfigTempo(); void carregarConfigTempo();

void salvarConfigPrevisao(); void carregarConfigPrevisao();
bool buscarPrevisaoOpenMeteo();
void calcularAhPrevisto();
void calibrarPrevisao();
void carregarEstatPrev();
float getAhPrevHoraAtual(); float getAhPrevRestanteDia();
int   getIndiceHoraAtual();
void  gerenciarPrevisao();

void calcularTotaisDia(RegistroDia& dia);
void salvarContadores(); void carregarContadores();
void salvarDiaFlash(uint16_t idx, const RegistroDia& dia);
bool carregarDiaFlash(uint16_t idx, RegistroDia& dia);
void salvarIndiceHistorico(); void carregarHistorico();
void acumularEnergia(); void atualizarDiaAtual();

void padFsIniciar();
void padCarregarArquivo();
void padroesSalvarSeSujo(bool forcar = false);
void padroesApagarTudo();
void padroesSincronizarDia(uint16_t a, uint8_t m, uint8_t d);
void atualizarPadroes();
void padroesRecalcular();
void padroesPrever(int hAgora, int minAgora);
int  padAchaCluster(float media, float durS, bool criar);
bool sobraSolarAgora();

void maquinaInvBaixa();
void controlarLampExt(); void controlarEnergia();
EstimativaTempo calcularTempoRestante();
void planoPrepararCache(int horaAgora, int idx);

bool bmsFresca();
void salvarConfigProtecao(); void carregarConfigProtecao(); void atualizarProtecao();

bool existeCredenciais(); bool existeWiFiConfig();
void carregarFlagsSetup();
void salvarCredenciais(const String& u, const String& p);
bool verificarLogin(const String& u, const String& p);
void salvarWifi(const String& ssid, const String& pass, const String& ip, const String& gw, const String& mask, const String& dns, bool ap);
void carregarWifi(String& ssid, String& pass, String& ip, String& gw, String& mask, String& dns, bool& ap);
void salvarConfigInversores(); void carregarConfigInversores();
void salvarLimiaresSinal(); void carregarLimiaresSinal();
void salvarLimiares(); void carregarLimiares();
void carregarCalibSensores();

void iniciarAP(); void iniciarAPEmergencial();
bool iniciarWiFiNB(const String& ssid, const String& pass, const String& ip, const String& gw, const String& mask, const String& dns);
void gerenciarWiFi();
bool wifiEstavelParaBLE();

void configurarRotas();
String gerarPagina(const String& titulo, const String& conteudo, bool comNav = true);
String barraProgresso(float pct, const String& label = "");
const char* nomeEstadoBaixa(EstadoBaixa e);
void addf(String& c, const char* fmt, ...);
void htmlEsc(const char* s, String& out);
void paginaInicio(const char* titulo);

void handleOTA(); void handleOTAUpload(); void handleOTAPrep();
void handleOTAEstado(); void handleOTAVersao(); void handleOTAFim();
void otaPrepararBLE();

void verificarTimeoutTeste();
void iniciarTesteRele(int k);

void carregarSaudeBateria();
void atualizarSaudeBateria();
void salvarSaudeSeSujo(bool forcar = false);

// Cargas externas
void salvarConfigIlum(); void salvarMedidasIlum(); void carregarConfigIlum();
void ilumHistCarregar(); void ilumHistSalvarSeSujo(bool forcar = false); void ilumHistApagar();
void atualizarIluminacao();
bool ilumCalAtiva(); bool ilumPend(int k); bool ilumIniciarCal(uint8_t want);
float ilumConsumoLigado();
void ilumVerificaPassivo(int k, float delta);
bool ilumNoturno(int k, const struct tm& t);
const char* ilumMotivoOff(int k);
void enviarCardIluminacao();
void ilumHtmlControle(String& c);
bool ilumProcessarAcao(const String& acao, String& msg);
void handleIluminacao();

// Calibracao automatica
bool calibAtiva(); void calibIniciar(); void calibCancelar(); void atualizarCalibracao();

// ═══ BLOCO 07 — LOGS PERSISTENTES ═══
void carregarLogsPersistentes() {
    if (logsCarregados) return;
    prefs.begin(LOG_NVS_NS, false);
    if (prefs.getUChar("ver", 0) != 2) {
        prefs.clear();
        prefs.putUChar("ver", 2);
    }
    uint16_t total = prefs.getUShort("total", 0);
    uint8_t  idx   = prefs.getUChar ("idx",   0);
    totalLogs = total;
    logIndex  = (idx < MAX_LOGS) ? idx : 0;
    uint16_t ini = (total > LOG_NVS_MAX) ? (total - LOG_NVS_MAX) : 0;
    for (uint16_t i = ini; i < total; i++) {
        char chave[8];
        snprintf(chave, sizeof(chave), "l%02u", (unsigned)(i % LOG_NVS_MAX));
        String s = prefs.getString(chave, "");
        if (s.length() > 0) {
            uint8_t pos = i % MAX_LOGS;
            strncpy(logs[pos], s.c_str(), LOG_MAX_LEN - 1);
            logs[pos][LOG_MAX_LEN - 1] = '\0';
        }
    }
    prefs.end();
    logSalvoTotal  = totalLogs;
    logsCarregados = true;
}

void salvarLogNVS(uint8_t pos, const char* msg) {
    char chave[8];
    snprintf(chave, sizeof(chave), "l%03d", pos);
    prefs.begin(LOG_NVS_NS, false);
    prefs.putString(chave, msg);
    prefs.putUShort("total", totalLogs);
    prefs.putUChar ("idx",   logIndex);
    prefs.end();
}

void adicionarLog(const char* msg) {
    if (!logsCarregados) carregarLogsPersistentes();
    char entrada[LOG_MAX_LEN];
    portENTER_CRITICAL(&logMux);
    totalLogs++;
    snprintf(entrada, sizeof(entrada), "[%05d] %s", totalLogs, msg);
    uint8_t pos = logIndex;
    strncpy(logs[pos], entrada, LOG_MAX_LEN - 1);
    logs[pos][LOG_MAX_LEN - 1] = '\0';
    logIndex = (logIndex + 1) % MAX_LOGS;
    portEXIT_CRITICAL(&logMux);
}

void salvarLogsPendentes(bool forcar) {
    static unsigned long tUlt = 0;
    unsigned long agora = millis();
    if (!forcar && agora - tUlt < LOGS_SALVAR_MS) return;
    tUlt = agora;

    uint16_t total; uint8_t idx;
    portENTER_CRITICAL(&logMux);
    total = totalLogs;
    idx   = logIndex;
    portEXIT_CRITICAL(&logMux);

    if (total == logSalvoTotal) return;

    uint32_t ini = logSalvoTotal;
    if ((uint32_t)(total - logSalvoTotal) > LOG_NVS_MAX) ini = total - LOG_NVS_MAX;

    prefs.begin(LOG_NVS_NS, false);
    for (uint32_t n = ini + 1; n <= (uint32_t)total; n++) {
        uint8_t posRam = (n - 1) % MAX_LOGS;
        char chave[8];
        snprintf(chave, sizeof(chave), "l%02u", (unsigned)((n - 1) % LOG_NVS_MAX));
        char copia[LOG_MAX_LEN];
        portENTER_CRITICAL(&logMux);
        memcpy(copia, logs[posRam], LOG_MAX_LEN);
        portEXIT_CRITICAL(&logMux);
        copia[LOG_MAX_LEN - 1] = '\0';
        prefs.putString(chave, copia);
    }
    prefs.putUShort("total", total);
    prefs.putUChar ("idx",   idx);
    prefs.end();
    logSalvoTotal = total;
}

void logRAM() {
    nvs_stats_t st;
    unsigned nu = 0, nt = 0;
    if (nvs_get_stats(NULL, &st) == ESP_OK) { nu = st.used_entries; nt = st.total_entries; }
    snprintf(tempBuf, sizeof(tempBuf), "RAM %.0fK max%.0fK r%d NVS%u/%u",
             esp_get_free_heap_size() / 1024.0f,
             heap_caps_get_largest_free_block(MALLOC_CAP_8BIT) / 1024.0f,
             (int)esp_reset_reason(), nu, nt);
    adicionarLog(tempBuf);
}

// ═══ BLOCO 08 — LED E BOTÃO ═══
void setupLED()  { pinMode(LED_AZUL, OUTPUT); digitalWrite(LED_AZUL, LOW); }

void atualizarLED() {
    if (!blinkAtivo) return;
    if (millis() - ultimoBlink >= 500) {
        ultimoBlink = millis();
        ledState    = !ledState;
        digitalWrite(LED_AZUL, ledState);
    }
}

void ledBlink()      { blinkAtivo = true; ultimoBlink = millis(); }
void ledFixo(bool v) { blinkAtivo = false; digitalWrite(LED_AZUL, v); }

void setupBotao() { pinMode(BOTAO_BOOT, INPUT_PULLUP); }

void verificarReset() {
    bool p = (digitalRead(BOTAO_BOOT) == LOW);
    if (p && !botaoSegurando) {
        botaoSegurando = true;
        botaoPressionadoEm = millis();
    }
    if (!p) botaoSegurando = false;
    if (botaoSegurando && millis() - botaoPressionadoEm >= TEMPO_RESET_MS) {
        adicionarLog("RESET TOTAL botao");
        for (int i = 0; i < 15; i++) {
            digitalWrite(LED_AZUL, HIGH); delay(80);
            digitalWrite(LED_AZUL, LOW);  delay(80);
        }
        if (padFsOk) {
            LittleFS.remove(PAD_ARQ);  LittleFS.remove(PAD_ARQ_TMP);
            LittleFS.remove(ILUM_ARQ); LittleFS.remove(ILUM_ARQ_TMP);
        }
        nvs_flash_erase();
        nvs_flash_init();
        ESP.restart();
    }
}

// ═══ BLOCO 09 — RELÉS (inversor unico + claridade + jardim + fonte) ═══
static inline void releSet(uint8_t pino, bool inv, bool on) { digitalWrite(pino, (on != inv) ? HIGH : LOW); }

void releAplicarTodos() {
    releSet(PIN_RELE_INV_ALTA, cfgInv.invertReleInvBaixa,   estados.invBaixa);
    releSet(PIN_RELE_LAMP_EXT,  cfgInv.invertReleLampExt,    estados.lampExt);
    releSet(PIN_RELE_LAMP_JARD, cfgInv.invertReleLampJardim, estados.lampJardim);
    releSet(PIN_RELE_FONTE,     cfgInv.invertReleFonte,      estados.fonte);
}

void setupReles() {
    pinMode(PIN_RELE_INV_ALTA, OUTPUT); pinMode(PIN_RELE_LAMP_EXT, OUTPUT);
    pinMode(PIN_RELE_LAMP_JARD, OUTPUT); pinMode(PIN_RELE_FONTE,    OUTPUT);
    estados = {false, false, false, false};
    releAplicarTodos();
    adicionarLog("Reles OFF v2.0");
}

void ligarInvBaixa()    { releSet(PIN_RELE_INV_ALTA, cfgInv.invertReleInvBaixa, true);  estados.invBaixa = true;  adicionarLog("Inversor ON"); }
void desligarInvBaixa() { releSet(PIN_RELE_INV_ALTA, cfgInv.invertReleInvBaixa, false); estados.invBaixa = false; adicionarLog("Inversor OFF"); }
void ligarLampExt()     { releSet(PIN_RELE_LAMP_EXT,  cfgInv.invertReleLampExt,  true);  estados.lampExt = true; }
void desligarLampExt()  { releSet(PIN_RELE_LAMP_EXT,  cfgInv.invertReleLampExt,  false); estados.lampExt = false; }
void ligarLampJardim()    { releSet(PIN_RELE_LAMP_JARD, cfgInv.invertReleLampJardim, true);  estados.lampJardim = true; }
void desligarLampJardim() { releSet(PIN_RELE_LAMP_JARD, cfgInv.invertReleLampJardim, false); estados.lampJardim = false; }
void ligarFonte()    { releSet(PIN_RELE_FONTE, cfgInv.invertReleFonte, true);  estados.fonte = true; }
void desligarFonte() { releSet(PIN_RELE_FONTE, cfgInv.invertReleFonte, false); estados.fonte = false; }

// 0 inversor | 1 claridade | 2 jardim | 3 fonte
void releSetK(int k, bool on) {
    switch (k) {
        case 0: if (on) ligarInvBaixa();    else desligarInvBaixa();    break;
        case 1: if (on) ligarLampExt();     else desligarLampExt();     break;
        case 2: if (on) ligarLampJardim();  else desligarLampJardim();  break;
        case 3: if (on) ligarFonte();       else desligarFonte();       break;
    }
}

// ═══ BLOCO 10 — SENSOR ADC PAINEL (filtro robusto) + BANCO + LEITURA CONSOLIDADA ═══
// Painel: leitura robusta do ADC (media aparada de 32 amostras) -> media movel de 24
// amostras (12 s) da TENSAO do sinal -> corrente. Degrau real (3 leituras seguidas no novo
// nivel) troca o patamar na hora; pico isolado e ignorado. O ruido do sensor e medido pela

static FiltroPainel fPnl;
float painelMvMedia = 0.0f;   // tensao suavizada do sensor (mV)
float painelRuidoA  = 0.0f;   // ruido estimado do sensor (A)

int lerADC(uint8_t pin) {
    long soma = 0;
    for (int i = 0; i < 30; i++) soma += analogRead(pin);
    return (int)(soma / 30);
}

float adicionarAmostraCorr(BufferCorr& buf, float nova) {
    buf.amostras[buf.indice] = nova;
    buf.indice = (buf.indice + 1) % BUFFER_CORRENTE;
    if (buf.total < BUFFER_CORRENTE) buf.total++;
    float soma = 0;
    for (uint8_t i = 0; i < buf.total; i++) soma += buf.amostras[i];
    return soma / buf.total;
}

// 32 leituras ordenadas; media das 20 centrais (descarta 6 de cada ponta) -> mV
static float lerMvPainelRobusto() {
    int a[PNL_AMOSTRAS];
    for (int i = 0; i < PNL_AMOSTRAS; i++) a[i] = analogRead(PIN_SENSOR_PAINEL);
    for (int i = 1; i < PNL_AMOSTRAS; i++) {
        int k = a[i], j = i - 1;
        while (j >= 0 && a[j] > k) { a[j + 1] = a[j]; j--; }
        a[j + 1] = k;
    }
    const int ini = PNL_AMOSTRAS / 5, fim = PNL_AMOSTRAS - ini;
    long s = 0;
    for (int i = ini; i < fim; i++) s += a[i];
    return ((float)s / (float)(fim - ini)) * (float)ADC_VREF / (float)ADC_BITS;
}

static void painelFiltrar(float mv) {
    FiltroPainel& f = fPnl;
    if (!f.iniciado) {
        f.iniciado = true;
        f.v[0] = mv; f.idx = 1; f.n = 1; f.degrau = 0;
        f.media = mv; f.ultimo = mv; f.ruidoMv = 5.0f;
        return;
    }

    float lim = fmaxf(PNL_STEP_MIN_MV, PNL_STEP_K * f.ruidoMv);
    if (f.n >= 3 && fabsf(mv - f.media) > lim) {
        if (f.degrau < PNL_STEP_N) f.seed[f.degrau] = mv;
        f.degrau++;
        if (f.degrau >= PNL_STEP_N) {            // mudanca real: novo patamar
            float s = 0;
            for (int k = 0; k < PNL_STEP_N; k++) s += f.seed[k];
            float m = s / PNL_STEP_N;
            for (int i = 0; i < PNL_JAN; i++) f.v[i] = m;
            f.idx = 0; f.n = PNL_JAN; f.degrau = 0;
            f.media = m; f.ultimo = mv;
        }
        return;                                  // pico isolado: ignorado
    }
    f.degrau = 0;

    float d = fabsf(mv - f.ultimo);              // ruido ~ |x[i]-x[i-1]| / 1,128
    if (d > 300.0f) d = 300.0f;
    f.ruidoMv += PNL_RUIDO_ALFA * ((d / 1.128f) - f.ruidoMv);
    if (f.ruidoMv < 1.0f) f.ruidoMv = 1.0f;
    f.ultimo = mv;

    f.v[f.idx] = mv;
    f.idx = (f.idx + 1) % PNL_JAN;
    if (f.n < PNL_JAN) f.n++;
    float s = 0;
    for (uint8_t i = 0; i < f.n; i++) s += f.v[i];
    f.media = s / f.n;
}

float lerCorrentePainel() {
    painelFiltrar(lerMvPainelRobusto());
    painelMvMedia = fPnl.media;
    sensores.sinalPainel_mV = (int)(fPnl.media + 0.5f);

    float sens = (calibPainel.sensMvA > 1.0f) ? calibPainel.sensMvA : PAINEL_SENS_MV_A;
    painelRuidoA = fPnl.ruidoMv / sens;
    float corr = -(fPnl.media - (float)calibPainel.offsetMV) / sens;

    // zona morta: cresce com o ruido residual da media (sensor ruim => zona maior)
    float erroMedia = painelRuidoA / sqrtf((float)fPnl.n);
    float zona = fmaxf(FILTRO_RUIDO_A, 2.0f * erroMedia);
    return (corr < zona) ? 0.0f : corr;
}

// Banco: 1=unico | 2=paralelo (I,Cap x nP) | 3=serie (V x nS) | 4=serie+paralelo
void calcularDadosBanco() {
    if (!dadosBMS.valido) return;

    float v = dadosBMS.tensao, i = dadosBMS.corrente, cap = dadosBMS.capacidadeAh;
    float nS = (float)banco.nS, nP = (float)banco.nP;

    switch (banco.modo) {
        case 2:  i *= nP; cap *= nP; break;
        case 3:  v *= nS; break;
        case 4:  v *= nS; i *= nP; cap *= nP; break;
        default: break;
    }
    dadosBanco.tensaoTotal     = v;
    dadosBanco.correnteTotal   = i;
    dadosBanco.capacidadeTotal = cap;
    dadosBanco.socPct          = dadosBMS.soc;
    dadosBanco.ciclos          = dadosBMS.ciclos;
    dadosBanco.potencia        = v * i;
}

void lerSensores() {
    esp_task_wdt_reset();

    sensores.correntePainel = lerCorrentePainel();

    bool bmsOK = dadosBMS.valido &&
    (millis() - dadosBMS.tUltimaDado < BMS_DADO_VALIDO_MS);

    if (bmsOK) {
        calcularDadosBanco();

        float corrFilt = adicionarAmostraCorr(bufBateria, dadosBanco.correnteTotal);
        if (fabsf(corrFilt) < BMS_FILTRO_RUIDO_A) corrFilt = 0.0f;

        sensores.correnteBateria  = corrFilt;
        sensores.tensaoBanco      = dadosBanco.tensaoTotal;
        sensores.temperaturaBMS   = dadosBMS.temperatura;
        sensores.socBMS           = dadosBMS.soc;
        sensores.ciclosBMS        = dadosBMS.ciclos;
        sensores.capacidadeBanco  = dadosBanco.capacidadeTotal;
    } else if (millis() - dadosBMS.tUltimaDado > 30000UL) {
        sensores.correnteBateria = 0.0f;
    }

    float casa = sensores.correntePainel - sensores.correnteBateria;
    if (casa < 0.0f) casa = 0.0f;
    sensores.correnteCasa = casa;

    float vBanco = (sensores.tensaoBanco > 1.0f) ? sensores.tensaoBanco : 12.0f;
    sensores.potenciaPainel  = sensores.correntePainel  * vBanco;
    sensores.potenciaBateria = sensores.correnteBateria * vBanco;
    sensores.potenciaCasa    = sensores.correnteCasa    * vBanco;

    esp_task_wdt_reset();

    if (millis() - ultimoHistSnap >= 1000) {
        ultimoHistSnap = millis();
        histCorrPainel[histSnapIdx] = sensores.correntePainel;
        histCorrCasa  [histSnapIdx] = sensores.correnteCasa;
        histCorrBat   [histSnapIdx] = sensores.correnteBateria;
        histSnapIdx = (histSnapIdx + 1) % HIST_SNAP_PONTOS;
        if (histSnapIdx == 0) histSnapFull = true;
    }
}

// ═══ BLOCO 11 — BLE BMS (JBD/LanmaoBMS) — NIMBLE ═══
void salvarConfigBMS() {
    prefs.begin("rrfs_bms", false);
    prefs.putString("mac", cfgBMS.macAddress);
    prefs.putBool  ("cfg", cfgBMS.configurada);
    prefs.putUChar ("ver", 25);
    prefs.end();
    adicionarLog("BMS config salva");
}

void carregarConfigBMS() {
    prefs.begin("rrfs_bms", true);
    uint8_t ver = prefs.getUChar("ver", 0);
    if (ver == 25) {
        String mac = prefs.getString("mac", "");
        strncpy(cfgBMS.macAddress, mac.c_str(), sizeof(cfgBMS.macAddress)-1);
        cfgBMS.macAddress[sizeof(cfgBMS.macAddress)-1] = '\0';
        cfgBMS.configurada = prefs.getBool("cfg", false);
    } else {
        cfgBMS.configurada = false;
        cfgBMS.macAddress[0] = '\0';
    }
    prefs.end();
    if (cfgBMS.configurada) {
        snprintf(tempBuf, sizeof(tempBuf), "BMS MAC: %s", cfgBMS.macAddress);
        adicionarLog(tempBuf);
    }
}

void salvarConfigBanco() {
    prefs.begin("rrfs_banco", false);
    prefs.putUChar("nS",   banco.nS);
    prefs.putUChar("nP",   banco.nP);
    prefs.putUChar("modo", banco.modo);
    prefs.putBool ("cfg",  banco.configurado);
    prefs.putUChar("ver",  26);
    prefs.end();

    char buf[96];
    snprintf(buf, sizeof(buf), "Banco salvo: Modo%d | %dS%dP (%d baterias)",
             banco.modo, banco.nS, banco.nP, banco.nS * banco.nP);
    adicionarLog(buf);
}

void carregarConfigBanco() {
    prefs.begin("rrfs_banco", true);
    uint8_t ver = prefs.getUChar("ver", 0);

    if (ver == 26) {
        banco.nS          = prefs.getUChar("nS",   1);
        banco.nP          = prefs.getUChar("nP",   1);
        banco.modo        = prefs.getUChar("modo", 1);
        banco.configurado = prefs.getBool ("cfg",  false);
    } else {
        banco = {1, 1, 1, false};
    }

    if (banco.nS < 1 || banco.nS > 8) banco.nS = 1;
    if (banco.nP < 1 || banco.nP > 8) banco.nP = 1;
    if (banco.modo < 1 || banco.modo > 4) banco.modo = 1;

    prefs.end();

    if (banco.configurado) {
        char buf[96];
        snprintf(buf, sizeof(buf), "Banco carregado: Modo%d | %dS%dP",
                 banco.modo, banco.nS, banco.nP);
        adicionarLog(buf);
    }
}

static uint16_t crc16Modbus(const uint8_t* d, size_t n) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < n; i++) {
        crc ^= d[i];
        for (int b = 0; b < 8; b++)
            crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : (crc >> 1);
    }
    return crc;
}

static void montarPedido(uint8_t* out, uint16_t reg, uint16_t qtd) {
    out[0] = 0xA5; out[1] = 0xA5; out[2] = 0x00; out[3] = 0x03;
    out[4] = (uint8_t)(reg >> 8); out[5] = (uint8_t)(reg & 0xFF);
    out[6] = (uint8_t)(qtd >> 8); out[7] = (uint8_t)(qtd & 0xFF);
    uint16_t c = crc16Modbus(out + 2, 6);
    out[8] = (uint8_t)(c & 0xFF);
    out[9] = (uint8_t)(c >> 8);
}

bool parsearDadosBMS(const uint8_t* d, size_t len) {
    if (len < 9) return false;
    if (d[0] != 0xA5 || d[1] != 0xA5 || d[3] != 0x03) return false;

    size_t bc    = d[4];
    size_t total = 5 + bc + 2;
    if (len < total) return false;

    uint16_t c = crc16Modbus(d + 2, total - 4);
    bool crcOk = (d[total - 2] == (c & 0xFF)) && (d[total - 1] == (c >> 8));
    static bool avisouCrc = false;
    if (!crcOk && !avisouCrc) {
        avisouCrc = true;
        adicionarLog("BMS: CRC difere (aceito)");
    }

    const uint8_t* r = d + 5;
    auto u16 = [&](int i) -> uint16_t {
        return (uint16_t)(((uint16_t)r[2 * i] << 8) | r[2 * i + 1]);
    };

    if (bc == 12) {                       // JANELA A: corrente, tensao, SOC
        int32_t iRaw = (int32_t)(((uint32_t)u16(0) << 16) | u16(1));
        float corr = iRaw * 0.01f;
        int32_t vRaw = (int32_t)(((uint32_t)u16(2) << 16) | u16(3));
        float tens = vRaw * 0.01f;
        uint16_t soc = u16(4);

        if (tens < 0.0f || tens > 200.0f) return false;
        if (corr < -500.0f || corr > 500.0f) return false;
        if (soc > 100) return false;

        dadosBMS.corrente    = corr;
        dadosBMS.tensao      = tens;
        dadosBMS.soc         = (float)soc;
        dadosBMS.valido      = true;
        dadosBMS.tUltimaDado = millis();
        return true;
    }

    if (bc == 6) {                        // JANELA B: capacidade, ciclos
        uint32_t capRaw = ((uint32_t)u16(0) << 16) | u16(1);
        float cap = capRaw * 0.01f;
        uint16_t ciclos = u16(2);
        if (cap > 100000.0f) return false;
        dadosBMS.capacidadeAh = cap;
        dadosBMS.ciclos       = ciclos;
        return true;
    }
    return false;
}

void bleNotifyCallback(BLERemoteCharacteristic* pChar,
                       uint8_t* pData, size_t length, bool isNotify) {
    if (length == 0) return;

    bleRxTotal++;

    if (bleRxLogRest > 0 && !bleRxPend) {
        uint8_t n = (length > sizeof(bleRxDump)) ? sizeof(bleRxDump) : (uint8_t)length;
        memcpy(bleRxDump, pData, n);
        bleRxDumpLen = n;
        bleRxPend    = true;
    }

    if (length > 64) return;

    if (ctrlBLE.bufferLen == 0) {
        if (!(length >= 2 && pData[0] == 0xA5 && pData[1] == 0xA5)) return;
    }

    if (ctrlBLE.bufferLen + length > sizeof(ctrlBLE.bufferRX)) {
        ctrlBLE.bufferLen = 0;
        return;
    }
    memcpy(ctrlBLE.bufferRX + ctrlBLE.bufferLen, pData, length);
    ctrlBLE.bufferLen += length;

    if (ctrlBLE.bufferLen < 5) return;

    size_t esperado = 5 + (size_t)ctrlBLE.bufferRX[4] + 2;
    if (esperado > sizeof(ctrlBLE.bufferRX)) {
        ctrlBLE.bufferLen = 0;
        return;
    }
    if (ctrlBLE.bufferLen < esperado) return;

    bool ok = parsearDadosBMS(ctrlBLE.bufferRX, ctrlBLE.bufferLen);
    ctrlBLE.bufferLen = 0;
    if (ok) ctrlBLE.falhasConsec = 0;
}

bool bleSolicitarDados() {
    if (ctrlBLE.estado != BLE_CONECTADO) return false;
    if (!bleCharTX || !bleClient || !bleClient->isConnected()) return false;

    static uint8_t janela = 0;
    uint8_t pedido[10];

    if (janela == 0) montarPedido(pedido, 0, 6);
    else             montarPedido(pedido, 10, 3);
    janela ^= 1;

    try {
        bleCharTX->writeValue(pedido, sizeof(pedido), false);
        return true;
    } catch (...) {
        adicionarLog("BMS: erro write");
        return false;
    }
}

const char* statusBLEStr() {
    if (bleManualOff && ctrlBLE.estado != BLE_CONECTADO) return "Desligado (manual)";
    switch (ctrlBLE.estado) {
        case BLE_DESCONECTADO: return "Desconectado";
        case BLE_ESCANEANDO:   return "Escaneando";
        case BLE_CONECTANDO:   return "Conectando";
        case BLE_CONECTADO:    return "Conectado";
        case BLE_FALHA:        return "Falha";
        default:               return "?";
    }
}

class BLECallbackScan : public BLEAdvertisedDeviceCallbacks {
    void onResult(const BLEAdvertisedDevice* device) override {
        bleVistos++;

        String mac = String(device->getAddress().toString().c_str());
        mac.toUpperCase();

        if (bleModoLista) {
            for (uint8_t i = 0; i < bleListaN; i++) {
                if (strcmp(bleLista[i].mac, mac.c_str()) == 0) {
                    bleLista[i].rssi = device->getRSSI();
                    return;
                }
            }
            if (bleListaN >= BLE_LISTA_MAX) return;

            String nm = device->haveName() ? String(device->getName().c_str()) : String("");
            String nl = nm; nl.toLowerCase();
            bool jbd = device->isAdvertisingService(BLEUUID(BMS_SERVICE_UUID)) ||
                       nl.indexOf("bms") >= 0 || nl.indexOf("jbd") >= 0 ||
                       nl.indexOf("xiaoxiang") >= 0 || nl.indexOf("lanmao") >= 0;
            if (nm.length() == 0 && !jbd) return;

            BleItem& it = bleLista[bleListaN];
            strncpy(it.mac, mac.c_str(), sizeof(it.mac) - 1);
            it.mac[sizeof(it.mac) - 1] = '\0';
            if (nm.length() == 0) nm = "(sem nome)";
            strncpy(it.nome, nm.c_str(), sizeof(it.nome) - 1);
            it.nome[sizeof(it.nome) - 1] = '\0';
            it.rssi = device->getRSSI();
            it.jbd  = jbd;
            bleListaN++;
            return;
        }

        if (!cfgBMS.configurada) return;
        if (!bleEncontrou && mac == String(cfgBMS.macAddress)) {
            bleEncontrou   = true;
            if (bleDispositivo) { delete bleDispositivo; bleDispositivo = nullptr; }
            bleDispositivo = new BLEAdvertisedDevice(*device);
            bleScan->stop();
        }
    }
};

// NimBLE-Arduino 2.x. v2.0: buffer LOCAL (tempBuf global e usado pela task principal)
class BLEClientCallback : public BLEClientCallbacks {
    void onConnect(BLEClient* c) override {}
    void onDisconnect(BLEClient* c, int reason) override {
        ctrlBLE.estado           = BLE_DESCONECTADO;
        ctrlBLE.notificacaoAtiva = false;
        ctrlBLE.bufferLen        = 0;
        char b[48];
        snprintf(b, sizeof(b), "BMS: BLE desconectado (motivo %d)", reason);
        adicionarLog(b);
    }
};

void bleIniciar() {
    if (bleIniciado) return;
    BLEDevice::init("RRFS");
    bleScan = BLEDevice::getScan();
    static BLECallbackScan cbScan;
    bleScan->setScanCallbacks(&cbScan, false);
    bleScan->setActiveScan(true);
    bleScan->setInterval(160);
    bleScan->setWindow(40);
    bleIniciado = true;
    logRAM();
}

static void wdtTimeout(uint32_t ms) {
    esp_task_wdt_config_t c = {
        .timeout_ms     = ms,
        .idle_core_mask = 0,
        .trigger_panic  = true
    };
    esp_task_wdt_reconfigure(&c);
}

void executarScanLista() {
    bleIniciar();
    bleListaN    = 0;
    bleVistos    = 0;
    bleModoLista = true;
    bleScanAtivo = true;
    adicionarLog("BLE: buscando dispositivos");

    bleScan->stop();
    bleScan->clearResults();
    bleScan->start((uint32_t)BLE_SCAN_LISTA_S * 1000UL, false);

    unsigned long tFimScan = millis() + (unsigned long)BLE_SCAN_LISTA_S * 1000UL;
    while (millis() < tFimScan) {
        esp_task_wdt_reset();
        server.handleClient();
        delay(50);
    }
    bleScan->stop();

    bleModoLista = false;
    bleScanAtivo = false;
    snprintf(tempBuf, sizeof(tempBuf), "BLE: %d lista / %u vistos",
             (int)bleListaN, (unsigned)bleVistos);
    adicionarLog(tempBuf);
}

static bool bleDescobrirCaracteristicas() {
    bleService = nullptr;
    bleCharRX = nullptr; bleCharRX2 = nullptr;
    bleCharTX = nullptr; bleCharTX2 = nullptr;

    BLERemoteService* s = bleClient->getService(
        BLEUUID("0000fffa-0000-1000-8000-00805f9b34fb"));

    if (!s) {
        const std::vector<BLERemoteService*>& servicos = bleClient->getServices(true);
        for (auto& srv : servicos) {
            String u = String(srv->getUUID().toString().c_str());
            u.toLowerCase();
            if (u.indexOf("fffa") >= 0) { s = srv; break; }
        }
    }

    if (!s) { adicionarLog("BMS: serviço FFFA não achado"); return false; }

    BLERemoteCharacteristic* tx = s->getCharacteristic(
        BLEUUID("0000fffb-0000-1000-8000-00805f9b34fb"));
    BLERemoteCharacteristic* rx = s->getCharacteristic(
        BLEUUID("0000fffc-0000-1000-8000-00805f9b34fb"));

    if (!tx) { adicionarLog("BMS: FFFB (TX) não achada"); return false; }
    if (!rx) { adicionarLog("BMS: FFFC (RX) não achada"); return false; }
    if (!rx->canNotify()) { adicionarLog("BMS: FFFC sem notify"); return false; }

    bleService = s;
    bleCharTX = tx;
    bleCharRX = rx;
    return true;
}

static void bleRegistrar(BLERemoteCharacteristic* ch) {
    if (!ch) return;
    bool ind = !ch->canNotify() && ch->canIndicate();
    bool ok  = ch->subscribe(!ind, bleNotifyCallback, true);
    if (!ok) { adicionarLog("BMS: falha ao assinar notify/indicate"); return; }
    adicionarLog("BMS: CCCD ativado");
}

void conectarBMS() {
    if (!cfgBMS.configurada || cfgBMS.macAddress[0] == '\0') return;
    if (ctrlBLE.estado == BLE_CONECTADO || ctrlBLE.estado == BLE_CONECTANDO) return;

    bleIniciar();
    adicionarLog("BMS: iniciando scan BLE");

    ctrlBLE.estado    = BLE_ESCANEANDO;
    ctrlBLE.bufferLen = 0;
    bleEncontrou      = false;
    bleModoLista      = false;
    bleVistos         = 0;

    if (bleDispositivo) { delete bleDispositivo; bleDispositivo = nullptr; }

    bleScan->stop();
    bleScan->clearResults();
    bleScan->start((uint32_t)BLE_SCAN_DURACAO_S * 1000UL, false);

    unsigned long tFimScan = millis() + (unsigned long)BLE_SCAN_DURACAO_S * 1000UL;
    while (millis() < tFimScan && !bleEncontrou) {
        esp_task_wdt_reset();
        server.handleClient();
        delay(50);
    }
    bleScan->stop();

    if (!bleEncontrou || !bleDispositivo) {
        ctrlBLE.estado = BLE_FALHA;
        ctrlBLE.falhasConsec++;
        snprintf(tempBuf, sizeof(tempBuf), "BMS: nao achada (vi %u disp)", (unsigned)bleVistos);
        adicionarLog(tempBuf);
        return;
    }

    adicionarLog("BMS: encontrada, conectando");

    ctrlBLE.estado      = BLE_CONECTANDO;
    ctrlBLE.tConectando = millis();

    if (!bleClient) {
        bleClient = BLEDevice::createClient();
        static BLEClientCallback cbCliente;
        bleClient->setClientCallbacks(&cbCliente, false);
        bleClient->setConnectTimeout(10000);
    } else if (bleClient->isConnected()) {
        bleClient->disconnect();
    }

    wdtTimeout(60000);
    esp_task_wdt_reset();
    bool conectou = bleClient->connect(bleDispositivo);
    esp_task_wdt_reset();
    wdtTimeout(30000);

    if (!conectou) {
        ctrlBLE.estado = BLE_FALHA;
        ctrlBLE.falhasConsec++;
        adicionarLog("BMS: falha conexão BLE");
        return;
    }

    wdtTimeout(60000);
    bool achou = bleDescobrirCaracteristicas();
    wdtTimeout(30000);
    esp_task_wdt_reset();

    if (!achou || !bleCharRX || !bleCharTX) {
        bleClient->disconnect();
        ctrlBLE.estado = BLE_FALHA;
        ctrlBLE.falhasConsec++;
        adicionarLog("BMS: serviço/características não achados");
        return;
    }

    bleRxTotal   = 0;
    bleRxPend    = false;
    bleRxLogRest = 3;

    bleRegistrar(bleCharRX);
    ctrlBLE.notificacaoAtiva = true;

    bleTxResposta = false;
    bleTxAmbos    = false;
    bleCharTX2    = nullptr;
    bleCharRX2    = nullptr;

    for (int i = 0; i < 3; i++) { delay(100); esp_task_wdt_reset(); }

    ctrlBLE.estado         = BLE_CONECTADO;
    ctrlBLE.falhasConsec   = 0;
    ctrlBLE.tUltimaLeitura = 0;
    ctrlBLE.tConectando    = millis();

    adicionarLog("BMS: BLE conectado OK");
    logRAM();
}

void desconectarBMS() {
    if (bleClient && bleClient->isConnected()) bleClient->disconnect();
    ctrlBLE.estado           = BLE_DESCONECTADO;
    ctrlBLE.notificacaoAtiva = false;
    ctrlBLE.bufferLen        = 0;
}

void gerenciarBLE() {
    if (bleRxPend) {
        char b[56];
        int p = snprintf(b, sizeof(b), "RX%u:", (unsigned)bleRxDumpLen);
        for (uint8_t i = 0; i < bleRxDumpLen && p < (int)sizeof(b) - 3; i++)
            p += snprintf(b + p, sizeof(b) - p, "%02X", bleRxDump[i]);
        adicionarLog(b);
        if (bleRxLogRest > 0) bleRxLogRest--;
        bleRxPend = false;
    }

    if (bleScanSolicitado) {
        bleScanSolicitado = false;
        executarScanLista();
        return;
    }

    if (!cfgBMS.configurada) return;
    if (bleManualOff) return;

    unsigned long agora = millis();
    bool emTeste = (bleTesteAte != 0 && (long)(bleTesteAte - agora) > 0);

    if (ctrlBLE.estado == BLE_CONECTADO) {
        if (emTeste) return;

        if (agora - ctrlBLE.tConectando > 20000UL &&
            (dadosBMS.tUltimaDado == 0 ||
             agora - dadosBMS.tUltimaDado > 20000UL)) {
            char b[60];
            snprintf(b, sizeof(b), "BMS: sem dados (rx=%u)", (unsigned)bleRxTotal);
            adicionarLog(b);
            desconectarBMS();
            ctrlBLE.falhasConsec++;
            return;
        }

        if (agora - ctrlBLE.tUltimaLeitura >= BLE_LEITURA_MS) {
            ctrlBLE.tUltimaLeitura = agora;
            esp_task_wdt_reset();
            server.handleClient();
            if (!bleSolicitarDados()) {
                ctrlBLE.estado = BLE_DESCONECTADO;
                ctrlBLE.falhasConsec++;
                adicionarLog("BMS: erro solicitação");
            }
            esp_task_wdt_reset();
        }
        return;
    }

    if (ctrlBLE.estado == BLE_FALHA || ctrlBLE.estado == BLE_DESCONECTADO) {
        unsigned long intervalo = BLE_RECONECT_MS;
        if (ctrlBLE.falhasConsec >  5) intervalo =  60000UL;
        if (ctrlBLE.falhasConsec > 10) intervalo = 300000UL;

        if (agora - ctrlBLE.tUltimoTentativa >= intervalo && wifiEstavelParaBLE()) {
            ctrlBLE.tUltimoTentativa = agora;
            server.handleClient();
            esp_task_wdt_reset();
            conectarBMS();
            esp_task_wdt_reset();
            server.handleClient();
        }
    }
}

// ═══ BLOCO 12 — SINAL ANALÓGICO: AC DO INVERSOR (GPIO35) ═══
static void atualizarSinalAC(SinalAC& s, int limiar,
                             unsigned long confLiga, unsigned long confDesliga,
                             const char* msgOn, const char* msgOff, unsigned long agora) {
    int limLiga = limiar + AC_HISTERESE_LIGA_MV;
    int limDesl = limiar - AC_HISTERESE_DESLIGA_MV;
    if (limDesl < 10) limDesl = 10;

    bool acima  = (s.mediaMV >= limLiga);
    bool abaixo = (s.mediaMV <  limDesl);

    if (!s.presente) {
        if (acima) {
            if (!s.aguardandoLigar) {
                s.aguardandoLigar    = true;
                s.tInicioConfirma    = agora;
                s.aguardandoDesligar = false;
            } else if (agora - s.tInicioConfirma >= confLiga) {
                s.presente        = true;
                s.aguardandoLigar = false;
                adicionarLog(msgOn);
            }
        } else {
            s.aguardandoLigar = false;
        }
    } else {
        if (abaixo) {
            if (!s.aguardandoDesligar) {
                s.aguardandoDesligar = true;
                s.tInicioConfirma    = agora;
                s.aguardandoLigar    = false;
            } else if (agora - s.tInicioConfirma >= confDesliga) {
                s.presente           = false;
                s.aguardandoDesligar = false;
                adicionarLog(msgOff);
            }
        } else {
            s.aguardandoDesligar = false;
        }
    }
}

void processarSinaisAnalogicos() {
    static float   buf[AC_BUFFER_SUAV] = {0};
    static uint8_t idx = 0, tot = 0;
    unsigned long agora = millis();

    server.handleClient();
    if (modoAP || WiFi.getMode() == WIFI_AP_STA) dnsServer.processNextRequest();
    esp_task_wdt_reset();

    long soma = 0; int cont = 0;
    unsigned long t0 = millis();
    while (millis() - t0 < AC_JANELA_MS) {
        soma += analogRead(PIN_AC_SINAL_ALTA);
        cont++;
        delayMicroseconds(150);
        if (cont % 20 == 0) esp_task_wdt_reset();
    }
    if (cont == 0) return;

    buf[idx] = ((float)soma / cont * ADC_VREF) / ADC_BITS;
    idx = (idx + 1) % AC_BUFFER_SUAV;
    if (tot < AC_BUFFER_SUAV) tot++;
    float s = 0;
    for (uint8_t i = 0; i < tot; i++) s += buf[i];
    acBaixa.mediaMV = s / tot;

    server.handleClient();
    esp_task_wdt_reset();
    atualizarSinalAC(acBaixa, limiarSinal.limiarAcMV, AC_CONFIRMA_MS, AC_CONFIRMA_MS,
                     "AC Inversor: PRESENTE", "AC Inversor: QUEDA", agora);
}

bool acBaixaPresente() { return acBaixa.presente; }

// ═══ BLOCO 13 — RELOGIO: NTP AUTOMATICO + AJUSTE MANUAL (SEM INTERNET) ═══
// - O NTP esta SEMPRE ativo (SNTP roda em segundo plano e corrige sozinho quando ha internet).
// - Sem internet: o usuario ajusta data/hora em Config; o relogio de sistema avanca sozinho.
// - O ultimo horario valido e salvo a cada 30 min e restaurado apos reboot.
// - ntpSincronizado = "relogio valido" (NTP ou manual). ntpReal = ja sincronizou pela internet.
#include <esp_sntp.h>

#define RELOGIO_EPOCH_MIN   1704067200UL   // 01/01/2024: antes disso o relogio e invalido
#define RELOGIO_SALVA_MS    1800000UL      // salva o horario a cada 30 min
#define RELOGIO_RETENTA_MS   300000UL      // sem NTP real: re-dispara o SNTP a cada 5 min

volatile bool ntpEvt = false;              // setado pelo callback do SNTP
bool          ntpReal = false;             // ja sincronizou pela internet nesta execucao
static unsigned long tRelogioSalvo = 0, tRelogioKick = 0;

static void ntpCb(struct timeval* tv) { ntpEvt = true; }
static inline bool relogioValido() { return time(nullptr) >= (time_t)RELOGIO_EPOCH_MIN; }

static void relogioConfigTZ() {            // (re)inicia o SNTP e aplica o fuso
    long off = (long)cfgTempo.fusoHoras * 3600L + (long)cfgTempo.fusoMinutos * 60L;
    configTime(off, 0, NTP_SERVER1, NTP_SERVER2);
}

static void relogioSalvarEpoch() {
    if (!relogioValido()) return;
    prefs.begin("rrfs_time", false);
    prefs.putUInt("last_ep", (uint32_t)time(nullptr));
    prefs.end();
}

static void relogioIniciar(uint32_t ultimoEpoch) {
    sntp_set_time_sync_notification_cb(ntpCb);
    relogioConfigTZ();
    if (!relogioValido() && ultimoEpoch >= RELOGIO_EPOCH_MIN) {
        struct timeval tv; tv.tv_sec = (time_t)ultimoEpoch; tv.tv_usec = 0;
        settimeofday(&tv, nullptr);
        adicionarLog("Relogio: restaurado do ultimo horario salvo");
    }
    if (relogioValido()) ntpSincronizado = true;
}

// Chamada dentro de obterTempoAtual() (timer interno): eventos do SNTP, salvamento e novo disparo
static void relogioManutencao() {
    unsigned long agora = millis();
    if (ntpEvt) {
        ntpEvt = false;
        ntpReal = true; ntpSincronizado = true; cfgTempo.sincronizado = true;
        tUltimoNTP = agora;
        tRelogioSalvo = agora;
        relogioSalvarEpoch();
        adicionarLog("Relogio: sincronizado pela internet (NTP)");
    }
    if (relogioValido()) {
        ntpSincronizado = true;
        if (agora - tRelogioSalvo >= RELOGIO_SALVA_MS) { tRelogioSalvo = agora; relogioSalvarEpoch(); }
    }
    if (!ntpReal && !modoAP && WiFi.status() == WL_CONNECTED && agora - tRelogioKick >= RELOGIO_RETENTA_MS) {
        tRelogioKick = agora;
        relogioConfigTZ();                 // nao bloqueia: so reinicia o SNTP
    }
}

void salvarConfigTempo() {
    prefs.begin("rrfs_time", false);
    prefs.putInt  ("fuso_h", cfgTempo.fusoHoras);
    prefs.putInt  ("fuso_m", cfgTempo.fusoMinutos);
    prefs.putUChar("ver", 26);
    prefs.end();
}

void carregarConfigTempo() {
    uint32_t ultimo = 0;
    prefs.begin("rrfs_time", true);
    cfgTempo.fusoHoras   = prefs.getInt("fuso_h", -3);
    cfgTempo.fusoMinutos = prefs.getInt("fuso_m", 0);
    ultimo               = prefs.getUInt("last_ep", 0);
    prefs.end();
    if (cfgTempo.fusoHoras < -12 || cfgTempo.fusoHoras > 14) cfgTempo.fusoHoras = -3;
    if (cfgTempo.fusoMinutos < 0 || cfgTempo.fusoMinutos > 59) cfgTempo.fusoMinutos = 0;
    cfgTempo.ntpAtivo     = true;          // sempre ativo
    cfgTempo.sincronizado = false;
    relogioIniciar(ultimo);
}

// Fuso alterado: so muda a hora LOCAL (o relogio UTC continua certo)
void relogioAplicarFuso() { relogioConfigTZ(); }

// Ajuste manual (sem internet). Com internet, o NTP sobrescreve no proximo ciclo.
bool relogioDefinirManual(int a, int m, int d, int h, int mi) {
    if (a < 2024 || a > 2099 || m < 1 || m > 12 || d < 1 || d > 31 || h < 0 || h > 23 || mi < 0 || mi > 59)
        return false;
    struct tm t0; memset(&t0, 0, sizeof(t0));
    t0.tm_year = a - 1900; t0.tm_mon = m - 1; t0.tm_mday = d;
    t0.tm_hour = h; t0.tm_min = mi; t0.tm_isdst = -1;
    time_t ep = mktime(&t0);                // usa o fuso configurado (TZ)
    if (ep < (time_t)RELOGIO_EPOCH_MIN) return false;
    struct timeval tv; tv.tv_sec = ep; tv.tv_usec = 0;
    settimeofday(&tv, nullptr);
    ntpSincronizado = true;
    tRelogioSalvo = millis();
    relogioSalvarEpoch();
    snprintf(tempBuf, sizeof(tempBuf), "Relogio manual: %02d/%02d/%04d %02d:%02d", d, m, a, h, mi);
    adicionarLog(tempBuf);
    return true;
}

void sincronizarNTP() {
    if (modoAP || WiFi.status() != WL_CONNECTED) {
        adicionarLog("NTP: sem WiFi");
        tUltimoNTP = millis() - INTERVALO_NTP_MS + 120000UL;
        return;
    }
    if (WiFi.RSSI() < -85) {
        adicionarLog("NTP: sinal fraco");
        tUltimoNTP = millis() - INTERVALO_NTP_MS + 120000UL;
        return;
    }

    adicionarLog("NTP: iniciando");
    ntpEvt = false;
    relogioConfigTZ();

    unsigned long tInicio = millis();
    while (millis() - tInicio < 5000UL && !ntpEvt) {
        esp_task_wdt_reset();
        server.handleClient();
        if (modoAP || WiFi.getMode() == WIFI_AP_STA) dnsServer.processNextRequest();
        delay(50);
    }
    if (ntpEvt) {
        relogioManutencao();               // processa o evento (flags + salva + log)
        tUltimoNTP = millis();
    } else {
        tUltimoNTP = millis() - INTERVALO_NTP_MS + 120000UL;   // tenta de novo em 2 min
        adicionarLog("NTP: timeout (segue tentando em segundo plano)");
    }
}

// Retorna false se o relogio ainda nao foi ajustado (sem NTP e sem ajuste manual).
// Cache de 500 ms (evita recalcular a cada chamada).
bool obterTempoAtual(struct tm& t) {
    static struct tm cache;
    static unsigned long tC = 0;
    static bool cacheOk = false;
    unsigned long agora = millis();

    if (cacheOk && agora - tC < 500UL) { t = cache; return true; }
    relogioManutencao();
    time_t now = time(nullptr);
    if (now < (time_t)RELOGIO_EPOCH_MIN) { cacheOk = false; ntpSincronizado = false; return false; }
    localtime_r(&now, &cache);
    tC = agora; cacheOk = true;
    t = cache;
    return true;
}

String formatarDataHora() {
    struct tm t;
    if (!obterTempoAtual(t)) return F("--/--/---- --:--");
    char buf[24];
    snprintf(buf, sizeof(buf), "%02d/%02d/%04d %02d:%02d",
             t.tm_mday, t.tm_mon+1, t.tm_year+1900, t.tm_hour, t.tm_min);
    return String(buf);
}

String formatarHora() {
    struct tm t;
    if (!obterTempoAtual(t)) return F("--:--");
    char buf[8];
    snprintf(buf, sizeof(buf), "%02d:%02d", t.tm_hour, t.tm_min);
    return String(buf);
}

// ═══ BLOCO 14 — PREVISÃO SOLAR (Open-Meteo, 8 modelos com pesos + calibração) ═══
// Regra de ouro: o painel deve gerar IGUAL OU ACIMA do previsto. Gerar menos so e
// normal quando o painel esta LIMITADO PELA DEMANDA (bateria cheia / sobra solar).
void salvarConfigPrevisao() {
    prefs.begin("rrfs_prev", false);
    prefs.putBool ("ativa",       cfgPrevisao.ativa);
    prefs.putFloat("lat",         cfgPrevisao.latitude);
    prefs.putFloat("lon",         cfgPrevisao.longitude);
    prefs.putFloat("painel_kw",   cfgPrevisao.painelKW);
    prefs.putFloat("fator_calib", cfgPrevisao.fatorCalib);
    prefs.putFloat("ctrl_a",      cfgPrevisao.controladorA);
    prefs.putBool ("configurada", cfgPrevisao.configurada);
    prefs.end();
}

void carregarConfigPrevisao() {
    prefs.begin("rrfs_prev", true);
    cfgPrevisao.configurada  = prefs.getBool ("configurada", false);
    cfgPrevisao.ativa        = prefs.getBool ("ativa",       false);
    cfgPrevisao.latitude     = prefs.getFloat("lat",         0.0f);
    cfgPrevisao.longitude    = prefs.getFloat("lon",         0.0f);
    cfgPrevisao.painelKW     = prefs.getFloat("painel_kw",   0.0f);
    cfgPrevisao.fatorCalib   = prefs.getFloat("fator_calib", PREV_FATOR_INICIAL);
    cfgPrevisao.controladorA = prefs.getFloat("ctrl_a",      0.0f);
    prefs.end();
    if (cfgPrevisao.fatorCalib < 0.3f || cfgPrevisao.fatorCalib > 2.0f)
        cfgPrevisao.fatorCalib = PREV_FATOR_INICIAL;
}

int getIndiceHoraAtual() {
    if (!previsao.valido) return -1;
    struct tm t; if (!obterTempoAtual(t)) return -1;
    auto toDias = [](int a, int m, int d) -> long {
        if (m < 3) { m += 12; a--; }
        return (long)365*a + a/4 - a/100 + a/400 + (153*m-457)/5 + d;
    };
    long diasBase  = toDias(previsao.anoBase, previsao.mesBase, previsao.diaBase);
    long diasAtual = toDias(t.tm_year+1900, t.tm_mon+1, t.tm_mday);
    long diff = (diasAtual - diasBase)*24L + (t.tm_hour - previsao.horaBase);
    if (diff < 0 || diff >= PREV_TOTAL_HORAS) return -1;
    return (int)diff;
}

float getAhPrevHoraAtual() {
    int idx = getIndiceHoraAtual();
    if (idx < 0 || idx >= PREV_TOTAL_HORAS) return 0.0f;
    return previsao.ahPrevisto[idx];
}

float getAhPrevRestanteDia() {
    int idx = getIndiceHoraAtual();
    if (idx < 0) return 0.0f;
    struct tm t;
    if (!obterTempoAtual(t)) return 0.0f;
    int hFalt = 24 - t.tm_hour;
    float total = 0.0f;
    for (int i = 0; i < hFalt && (idx + i) < PREV_TOTAL_HORAS; i++) {
        float w = (i == 0) ? (60 - t.tm_min) / 60.0f : 1.0f;
        total += previsao.ahPrevisto[idx + i] * w;
    }
    return total;
}

void carregarEstatPrev() {
    if (estPrev.carregado) return;
    estPrev.carregado = true;
    prefs.begin("rrfs_prev", true);
    estPrev.err  = prefs.getFloat ("st_err",  0.0f);
    estPrev.prev = prefs.getFloat ("st_prev", 0.0f);
    estPrev.real = prefs.getFloat ("st_real", 0.0f);
    estPrev.n    = prefs.getUShort("st_n",    0);
    size_t len = prefs.getBytes("mstat", &estMod, sizeof(estMod));
    prefs.end();
    if (len != sizeof(estMod)) {
        memset(&estMod, 0, sizeof(estMod));
        for (int m = 0; m < PREV_MODELOS; m++) estMod.peso[m] = 1.0f;
    }
}

static void salvarEstatPrev() {
    prefs.begin("rrfs_prev", false);
    prefs.putFloat ("st_err",  estPrev.err);
    prefs.putFloat ("st_prev", estPrev.prev);
    prefs.putFloat ("st_real", estPrev.real);
    prefs.putUShort("st_n",    estPrev.n);
    prefs.putBytes ("mstat",   &estMod, sizeof(estMod));
    prefs.end();
}

// Peso de cada modelo = 1/erro_relativo^2 (normalizado). Modelos sem historico = media.
static void prevAtualizarPesos() {
    float w[PREV_MODELOS], soma = 0; int conhecidos = 0;
    for (int m = 0; m < PREV_MODELOS; m++) {
        w[m] = -1.0f;
        if (estMod.n[m] >= 5 && estMod.prev[m] > 0.01f) {
            float r = estMod.err[m] / estMod.prev[m];
            if (r < 0.05f) r = 0.05f;
            w[m] = 1.0f / (r * r);
            soma += w[m]; conhecidos++;
        }
    }
    float media = conhecidos ? soma / conhecidos : 1.0f;
    float mx = 0;
    for (int m = 0; m < PREV_MODELOS; m++) { if (w[m] < 0) w[m] = media; if (w[m] > mx) mx = w[m]; }
    for (int m = 0; m < PREV_MODELOS; m++) {
        float p = (mx > 0) ? w[m] / mx : 1.0f;
        estMod.peso[m] = (p < 0.03f) ? 0.03f : p;
    }
}

static float prevRadEfetiva(float rad) {
    if (rad < PREV_RAD_CORTE) return 0.0f;
    float f = (rad >= PREV_RAD_PLENA) ? 1.0f : 0.70f + 0.30f * (rad / PREV_RAD_PLENA);
    return rad * f;
}

static float prevAhDeRad(float rad) {
    float vBanco = (dadosBMS.valido && dadosBanco.tensaoTotal > 1.0f) ? dadosBanco.tensaoTotal : 12.0f;
    float tetoA  = (cfgPrevisao.controladorA > 0.0f) ? cfgPrevisao.controladorA * PREV_CTRL_EFIC : 0.0f;
    float a = prevRadEfetiva(rad) * cfgPrevisao.painelKW / vBanco * cfgPrevisao.fatorCalib;
    if (tetoA > 0.0f && a > tetoA) a = tetoA;
    return a;
}

void calcularAhPrevisto() {
    carregarEstatPrev();
    for (int d = 0; d < PREV_DIAS; d++) previsao.ahDia[d] = 0.0f;

    for (int h = 0; h < PREV_TOTAL_HORAS; h++) {
        // Open-Meteo: indice i = MEDIA DA HORA ANTERIOR. Energia de h:00..h+1:00 esta em h+1.
        int   src = h + 1;
        float rad = 0.0f, sw = 0.0f;
        if (src < PREV_TOTAL_HORAS) {
            for (int m = 0; m < PREV_MODELOS; m++) {
                if (!previsao.modeloOk[m]) continue;
                uint16_t r = previsao.radModelo[m][src];
                if (r == 0xFFFF) continue;
                float w = previsao.modoUnico ? 1.0f : estMod.peso[m];
                rad += w * (float)r;
                sw  += w;
            }
        }
        rad = (sw > 0.0f) ? rad / sw : 0.0f;

        float corrA = prevAhDeRad(rad);
        previsao.ahPrevisto[h] = corrA;
        int dIdx = h / 24;
        if (dIdx < PREV_DIAS) previsao.ahDia[dIdx] += corrA;
    }
}

void calibrarPrevisao() {
    carregarEstatPrev();
    if (!previsao.valido || !cfgPrevisao.configurada) return;

    struct tm t;
    if (!obterTempoAtual(t)) return;

    // Painel limitado pela demanda: bateria quase cheia OU sobra solar em curso
    if (bmsFresca() && (dadosBMS.soc >= PREV_SOC_LIMITE || sobraSolarAgora()))
        estPrev.limitado = true;

    if (estPrev.horaAv == 255) {
        estPrev.horaAv   = t.tm_hour;
        estPrev.pular    = true;
        estPrev.limitado = false;
        return;
    }
    if (t.tm_hour == estPrev.horaAv) return;
    if (acum.horaAtual != t.tm_hour) return;

    int  horaFim = estPrev.horaAv;
    bool lim     = estPrev.limitado;
    bool pular   = estPrev.pular;
    estPrev.horaAv   = t.tm_hour;
    estPrev.limitado = false;
    estPrev.pular    = false;

    if (pular) return;
    if (t.tm_hour != (horaFim + 1) % 24) return;
    if (t.tm_hour == 0) return;
    if (!bmsFresca()) return;

    int idx = getIndiceHoraAtual();
    if (idx < 1) return;

    float ahReal    = histDiaAtual.horas[horaFim].painelAh;
    float ahPrevCal = previsao.ahPrevisto[idx - 1];
    if (ahPrevCal < 0.3f) return;

    float dif = ahPrevCal - ahReal;                  // >0 = previu ACIMA
    bool censurada = lim && (dif > 0.0f);

    if (!censurada) {
        if (estPrev.dia != (uint8_t)t.tm_mday) {
            estPrev.dia = t.tm_mday;
            estPrev.hErr = estPrev.hPrev = estPrev.hReal = 0;
            estPrev.hN = 0;
        }
        float erro = (dif > 0.0f) ? dif * PREV_PESO_SUPERESTIMA : -dif * PREV_PESO_SUBESTIMA;
        const float k = 0.97f;
        estPrev.err  = estPrev.err  * k + erro;
        estPrev.prev = estPrev.prev * k + ahPrevCal;
        estPrev.real = estPrev.real * k + ahReal;
        if (estPrev.n < 65000) estPrev.n++;
        estPrev.hErr  += erro;
        estPrev.hPrev += ahPrevCal;
        estPrev.hReal += ahReal;
        estPrev.hN++;
    }

    if (!previsao.modoUnico) {
        const float k = 0.97f;
        for (int m = 0; m < PREV_MODELOS; m++) {
            if (!previsao.modeloOk[m]) continue;
            uint16_t r = previsao.radModelo[m][idx];
            if (r == 0xFFFF) continue;
            float pm = prevAhDeRad((float)r);
            if (pm < 0.3f && ahReal < 0.3f) continue;
            float d = pm - ahReal;
            if (lim && d > 0.0f) continue;
            float e = (d > 0.0f) ? d * PREV_PESO_SUPERESTIMA : -d * PREV_PESO_SUBESTIMA;
            estMod.err[m]  = estMod.err[m]  * k + e;
            estMod.prev[m] = estMod.prev[m] * k + pm;
            if (estMod.n[m] < 65000) estMod.n[m]++;
        }
        prevAtualizarPesos();
    }
    salvarEstatPrev();

    if (censurada) { calcularAhPrevisto(); return; }
    if (ahReal < 0.1f)    { calcularAhPrevisto(); return; }
    if (ahPrevCal < 1.0f) { calcularAhPrevisto(); return; }
    float tetoA = (cfgPrevisao.controladorA > 0.0f) ? cfgPrevisao.controladorA * PREV_CTRL_EFIC : 0.0f;
    if (tetoA > 0.0f && ahPrevCal >= tetoA * 0.98f) { calcularAhPrevisto(); return; }

    float ahPrevBruto = ahPrevCal / cfgPrevisao.fatorCalib;
    float nf = ahReal / ahPrevBruto;
    if (nf < 0.2f) nf = 0.2f;
    if (nf > 2.0f) nf = 2.0f;

    float alfa = (nf < cfgPrevisao.fatorCalib) ? PREV_ALFA_ALTA : PREV_ALFA_ALTA;
    cfgPrevisao.fatorCalib += alfa * (nf - cfgPrevisao.fatorCalib);
    if (cfgPrevisao.fatorCalib < 0.3f) cfgPrevisao.fatorCalib = 0.3f;
    if (cfgPrevisao.fatorCalib > 2.0f) cfgPrevisao.fatorCalib = 2.0f;

    calcularAhPrevisto();
    prefs.begin("rrfs_prev", false);
    prefs.putFloat("fator_calib", cfgPrevisao.fatorCalib);
    prefs.end();

    snprintf(tempBuf, sizeof(tempBuf), "Prev h%02d: real %.1f prev %.1f fator %.2f",
             horaFim, ahReal, ahPrevCal, cfgPrevisao.fatorCalib);
    adicionarLog(tempBuf);
}

// Le um array JSON de numeros. null -> -1. Retorna quantidade lida.
static int prevParseArr(const String& body, const char* chave, float* out) {
    int pos = body.indexOf(chave);
    if (pos < 0) return 0;
    pos += strlen(chave);
    const char* s = body.c_str() + pos;
    int count = 0;
    while (count < PREV_TOTAL_HORAS && *s) {
        while (*s == ' ') s++;
        if (*s == ']') break;
        float val;
        if (strncmp(s, "null", 4) == 0) { val = -1.0f; s += 4; }
        else {
            char* fim;
            val = strtof(s, &fim);
            if (fim == s) break;
            s = fim;
            if (val < 0.0f) val = 0.0f;
        }
        out[count++] = val;
        while (*s && *s != ',' && *s != ']') s++;
        if (*s == ',') s++;
    }
    return count;
}

#if PREV_USAR_INCLINADO
  #define PREV_VAR_NOME "global_tilted_irradiance"
#else
  #define PREV_VAR_NOME "shortwave_radiation"
#endif

static int prevHttp(bool multi, String& body) {
    char url[640];
    char extra[56] = "";
    #if PREV_USAR_INCLINADO
    float incl = fabsf(cfgPrevisao.latitude);
    if (incl < 10.0f) incl = 10.0f;
    if (incl > 40.0f) incl = 40.0f;
    int azim = (cfgPrevisao.latitude >= 0.0f) ? 0 : 180;
    snprintf(extra, sizeof(extra), "&tilt=%.0f&azimuth=%d", incl, azim);
    #endif
    int n = snprintf(url, sizeof(url),
             "http://api.open-meteo.com/v1/forecast?latitude=%.4f&longitude=%.4f"
             "&hourly=" PREV_VAR_NOME "%s&forecast_days=7&timezone=auto",
             cfgPrevisao.latitude, cfgPrevisao.longitude, extra);
    if (multi) {
        n += snprintf(url + n, sizeof(url) - n, "&models=");
        for (int m = 0; m < PREV_MODELOS && n < (int)sizeof(url) - 40; m++)
            n += snprintf(url + n, sizeof(url) - n, "%s%s", m ? "," : "", PREV_MODELO_ID[m]);
    }

    HTTPClient http;
    http.begin(url);
    http.setTimeout(multi ? 12000 : 6000);
    http.setConnectTimeout(3000);

    esp_task_wdt_reset();
    server.handleClient();
    int code = http.GET();
    esp_task_wdt_reset();
    if (code == 200) body = http.getString();
    http.end();
    esp_task_wdt_reset();
    server.handleClient();
    return code;
}

bool buscarPrevisaoOpenMeteo() {
    if (WiFi.status() != WL_CONNECTED || !cfgPrevisao.configurada) return false;
    if (WiFi.RSSI() < -85) { adicionarLog("Prev: sinal fraco"); return false; }
    if (esp_get_free_heap_size() < 60000) { adicionarLog("Prev: pouca RAM, adiada"); return false; }

    carregarEstatPrev();

    bool multi = heap_caps_get_largest_free_block(MALLOC_CAP_8BIT) >= PREV_HEAP_MIN_MULTI;
    String body;
    int code = prevHttp(multi, body);
    if (code == 400 && multi) {
        adicionarLog("Prev: modelos recusados, modo unico");
        multi = false;
        body = "";
        code = prevHttp(false, body);
    }
    if (code != 200) {
        snprintf(tempBuf, sizeof(tempBuf), "Prev: HTTP %d", code);
        adicionarLog(tempBuf);
        return false;
    }
    if (body.length() < 100) { adicionarLog("Prev: resposta vazia"); return false; }

    int anoB = 0, mesB = 0, diaB = 0, horaB = 0;
    int pT = body.indexOf("\"time\":[\"");
    if (pT >= 0) {
        pT += 9;
        anoB  = body.substring(pT,      pT + 4).toInt();
        mesB  = body.substring(pT + 5,  pT + 7).toInt();
        diaB  = body.substring(pT + 8,  pT + 10).toInt();
        horaB = body.substring(pT + 11, pT + 13).toInt();
    }
    if (anoB < 2020 || mesB < 1 || mesB > 12 || diaB < 1 || diaB > 31) {
        struct tm tn;
        if (!obterTempoAtual(tn)) return false;
        anoB = tn.tm_year + 1900; mesB = tn.tm_mon + 1; diaB = tn.tm_mday; horaB = 0;
    }

    int pU = body.indexOf("\"utc_offset_seconds\":");
    if (pU >= 0) {
        long offApi = body.substring(pU + 21).toInt();
        long offDev = (long)cfgTempo.fusoHoras * 3600L + (long)cfgTempo.fusoMinutos * 60L;
        if (offApi != offDev) {
            snprintf(tempBuf, sizeof(tempBuf), "Prev: fuso API %ldh != relogio %ldh",
                     offApi / 3600L, offDev / 3600L);
            adicionarLog(tempBuf);
        }
    }

    static float tmp[PREV_TOTAL_HORAS];
    char chave[96];
    int  okCount = 0;
    for (int m = 0; m < PREV_MODELOS; m++) { previsao.modeloOk[m] = false; }

    if (multi) {
        for (int m = 0; m < PREV_MODELOS; m++) {
            snprintf(chave, sizeof(chave), "\"" PREV_VAR_NOME "_%s\":[", PREV_MODELO_ID[m]);
            int count = prevParseArr(body, chave, tmp);
            int validos = 0;
            for (int i = 0; i < count; i++) if (tmp[i] >= 0.0f) validos++;
            if (count < 24 || validos < 24) continue;
            for (int i = 0; i < PREV_TOTAL_HORAS; i++)
                previsao.radModelo[m][i] = (i < count && tmp[i] >= 0.0f)
                                           ? (uint16_t)(tmp[i] + 0.5f) : 0xFFFF;
            previsao.modeloOk[m] = true;
            okCount++;
        }
    } else {
        snprintf(chave, sizeof(chave), "\"" PREV_VAR_NOME "\":[");
        int count = prevParseArr(body, chave, tmp);
        if (count >= 24) {
            for (int i = 0; i < PREV_TOTAL_HORAS; i++)
                previsao.radModelo[0][i] = (i < count && tmp[i] >= 0.0f)
                                           ? (uint16_t)(tmp[i] + 0.5f) : 0xFFFF;
            previsao.modeloOk[0] = true;
            okCount = 1;
        }
    }
    body = "";
    if (okCount == 0) { adicionarLog("Prev: sem dados de radiacao"); return false; }

    previsao.modoUnico    = !multi;
    previsao.horaBase     = horaB;
    previsao.diaBase      = diaB;
    previsao.mesBase      = mesB;
    previsao.anoBase      = anoB;
    previsao.tAtualizacao = millis();
    previsao.valido       = true;
    prevAtualizarPesos();
    calcularAhPrevisto();
    snprintf(tempBuf, sizeof(tempBuf), "Prev OK %d modelo(s)%s", okCount, multi ? "" : " (unico)");
    adicionarLog(tempBuf);
    return true;
}

void gerenciarPrevisao() {
    if (!cfgPrevisao.ativa || !cfgPrevisao.configurada) return;
    if (WiFi.status() != WL_CONNECTED || modoAP) return;
    if (millis() - tUltimaReconWifi2 < 30000UL) return;

    unsigned long agora = millis();
    if (!previsao.valido || agora - tUltimaPrevisao >= INTERVALO_PREVISAO_MS) {
        tUltimaPrevisao = agora;
        esp_task_wdt_reset();
        server.handleClient();
        buscarPrevisaoOpenMeteo();
        esp_task_wdt_reset();
        server.handleClient();
    }
    calibrarPrevisao();
}

// ═══ BLOCO 15 — HISTÓRICO DE ENERGIA (30 DIAS) ═══
void calcularTotaisDia(RegistroDia& dia) {
    dia.totalPainelAh = dia.totalCasaAh =
    dia.totalBatCargAh = dia.totalBatDescAh = 0;
    for (uint8_t h = 0; h < HIST_HORAS; h++) {
        dia.totalPainelAh  += dia.horas[h].painelAh;
        dia.totalCasaAh    += dia.horas[h].casaAh;
        dia.totalBatCargAh += dia.horas[h].batCargAh;
        dia.totalBatDescAh += dia.horas[h].batDescAh;
    }
}

void salvarContadores() {
    prefs.begin("rrfs_cnt", false);
    prefs.putFloat("p_ah",  contadores.painelAh);
    prefs.putFloat("c_ah",  contadores.casaAh);
    prefs.putFloat("bc_ah", contadores.batCargAh);
    prefs.putFloat("bd_ah", contadores.batDescAh);
    prefs.end();
}

void carregarContadores() {
    prefs.begin("rrfs_cnt", true);
    contadores.painelAh  = prefs.getFloat("p_ah",  0.0f);
    contadores.casaAh    = prefs.getFloat("c_ah",  0.0f);
    contadores.batCargAh = prefs.getFloat("bc_ah", 0.0f);
    contadores.batDescAh = prefs.getFloat("bd_ah", 0.0f);
    prefs.end();
}

void salvarDiaFlash(uint16_t idx, const RegistroDia& dia) {
    DiaCompacto c;
    memset(&c, 0, sizeof(c));
    c.ano = dia.ano; c.mes = dia.mes; c.dia = dia.dia; c.valido = dia.valido ? 1 : 0;
    for (int h = 0; h < HIST_HORAS; h++) {
        c.h[h][0] = ahParaU16(dia.horas[h].painelAh);
        c.h[h][1] = ahParaU16(dia.horas[h].casaAh);
        c.h[h][2] = ahParaU16(dia.horas[h].batCargAh);
        c.h[h][3] = ahParaU16(dia.horas[h].batDescAh);
    }
    char ns[12];
    snprintf(ns, sizeof(ns), "rh%03d", idx % HIST_DIAS);
    prefs.begin(ns, false);
    size_t w = prefs.putBytes("d", &c, sizeof(c));
    prefs.end();
    static bool avisou = false;
    if (w != sizeof(c) && !avisou) {
        avisou = true;
        adicionarLog("NVS CHEIO: falha gravar historico");
    }
}

bool carregarDiaFlash(uint16_t idx, RegistroDia& dia) {
    char ns[12];
    snprintf(ns, sizeof(ns), "rh%03d", idx % HIST_DIAS);
    DiaCompacto c;
    prefs.begin(ns, true);
    size_t len = prefs.getBytes("d", &c, sizeof(c));
    prefs.end();
    if (len != sizeof(c) || !c.valido) return false;
    memset(&dia, 0, sizeof(RegistroDia));
    dia.ano = c.ano; dia.mes = c.mes; dia.dia = c.dia; dia.valido = true;
    for (int h = 0; h < HIST_HORAS; h++) {
        dia.horas[h].painelAh  = c.h[h][0] / 100.0f;
        dia.horas[h].casaAh    = c.h[h][1] / 100.0f;
        dia.horas[h].batCargAh = c.h[h][2] / 100.0f;
        dia.horas[h].batDescAh = c.h[h][3] / 100.0f;
    }
    calcularTotaisDia(dia);
    return true;
}

void salvarIndiceHistorico() {
    prefs.begin("rrfs_hidx", false);
    prefs.putUChar ("ver",   HIST_KEY_VER);
    prefs.putUShort("idx",   histIndiceAtual);
    prefs.putUShort("total", histTotalDias);
    prefs.end();
}

void carregarHistorico() {
    prefs.begin("rrfs_hidx", true);
    uint8_t ver = prefs.getUChar("ver", 0);
    if (ver != HIST_KEY_VER) {
        prefs.end();
        for (uint16_t i = 0; i < HIST_DIAS; i++) {
            char ns[12];
            snprintf(ns, sizeof(ns), "rh%03d", i);
            prefs.begin(ns, false);
            prefs.clear();
            prefs.end();
        }
        histIndiceAtual = 0;
        histTotalDias = 0;
        memset(&histDiaAtual, 0, sizeof(RegistroDia));
        salvarIndiceHistorico();
        adicionarLog("Hist reset (compacto)");
        return;
    }
    histIndiceAtual = prefs.getUShort("idx",   0);
    histTotalDias   = prefs.getUShort("total", 0);
    prefs.end();
    if (histTotalDias > 0 && !carregarDiaFlash(histIndiceAtual, histDiaAtual))
        memset(&histDiaAtual, 0, sizeof(RegistroDia));
}

void atualizarDiaAtual() {
    unsigned long agora = millis();
    if (agora - ultimaAtualizacaoDia < 60000UL && diaCache != 0) return;
    ultimaAtualizacaoDia = agora;
    struct tm t;
    if (obterTempoAtual(t)) {
        diaCache = t.tm_mday;
        mesCache = t.tm_mon+1;
        anoCache = t.tm_year+1900;
    } else if (!diaCache) {
        diaCache = 1; mesCache = 1; anoCache = 2024;
    }
}

void acumularEnergia() {
    // Relógio não confiável (NTP ligado e ainda não sincronizou): não abre dia falso
    if (cfgTempo.ntpAtivo && !ntpSincronizado) return;
    atualizarDiaAtual();
    unsigned long agora = millis();
    struct tm t;
    uint8_t  hA=0, dA=diaCache, mA=mesCache;
    uint16_t aA=anoCache;
    if (obterTempoAtual(t)) {
        hA=t.tm_hour; dA=t.tm_mday; mA=t.tm_mon+1; aA=t.tm_year+1900;
    } else {
        hA=(agora/3600000UL)%24;
    }

    if (acum.ultimoAcum == 0) {
        acum.ultimoAcum=agora;
        acum.horaAtual=hA; acum.diaAtual=dA; acum.mesAtual=mA; acum.anoAtual=aA;
        bool diaEx=false;
        if (histTotalDias>0) {
            RegistroDia dT;
            if (carregarDiaFlash(histIndiceAtual,dT) &&
                dT.dia==dA && dT.mes==mA && dT.ano==aA)
                { histDiaAtual=dT; diaEx=true; }
        }
        if (!diaEx) {
            memset(&histDiaAtual,0,sizeof(RegistroDia));
            histDiaAtual.ano=aA; histDiaAtual.mes=mA; histDiaAtual.dia=dA; histDiaAtual.valido=true;
            if (histTotalDias==0) {
                histIndiceAtual=0;
                histTotalDias=1;
            } else {
                RegistroDia dT;
                if (carregarDiaFlash(histIndiceAtual,dT) &&
                    (dT.dia!=dA||dT.mes!=mA||dT.ano!=aA)) {
                    histIndiceAtual=(histIndiceAtual+1)%HIST_DIAS;
                    if (histTotalDias<HIST_DIAS) histTotalDias++;
                }
            }
            salvarDiaFlash(histIndiceAtual,histDiaAtual);
            salvarIndiceHistorico();
        }
        padroesSincronizarDia(aA, mA, dA);
        return;
    }

    float dH=(float)(agora-acum.ultimoAcum)/3600000.0f;
    acum.ultimoAcum=agora;
    if (dH>0.1f) dH=0.1f;

    float ip=sensores.correntePainel;
    float ic=sensores.correnteCasa;
    float ib=sensores.correnteBateria;

    if (ip>0.15f)  acum.painelAh  += ip*dH;
    if (ic>0.3f)   acum.casaAh    += ic*dH;
    if (ib>0.3f)   acum.batCargAh += ib*dH;
    if (ib<-0.3f)  acum.batDescAh += fabsf(ib)*dH;

    bool mudouHora=(hA!=acum.horaAtual);
    bool mudouDia =(dA!=acum.diaAtual||mA!=acum.mesAtual||aA!=acum.anoAtual);

    if (mudouHora||mudouDia) {
        uint8_t hi=acum.horaAtual%HIST_HORAS;
        histDiaAtual.horas[hi].painelAh  += acum.painelAh;
        histDiaAtual.horas[hi].casaAh    += acum.casaAh;
        histDiaAtual.horas[hi].batCargAh += acum.batCargAh;
        histDiaAtual.horas[hi].batDescAh += acum.batDescAh;
        calcularTotaisDia(histDiaAtual);
        contadores.painelAh  += acum.painelAh;
        contadores.casaAh    += acum.casaAh;
        contadores.batCargAh += acum.batCargAh;
        contadores.batDescAh += acum.batDescAh;
        if (mudouDia) {
            salvarDiaFlash(histIndiceAtual,histDiaAtual);
            padroesSalvarSeSujo(true);
            histIndiceAtual=(histIndiceAtual+1)%HIST_DIAS;
            if (histTotalDias<HIST_DIAS) histTotalDias++;
            memset(&histDiaAtual,0,sizeof(RegistroDia));
            histDiaAtual.ano=aA; histDiaAtual.mes=mA; histDiaAtual.dia=dA; histDiaAtual.valido=true;
            padroesSincronizarDia(aA, mA, dA);
        }
        salvarDiaFlash(histIndiceAtual,histDiaAtual);
        salvarIndiceHistorico();
        salvarContadores();
        acum.painelAh=acum.casaAh=acum.batCargAh=acum.batDescAh=0;
        acum.horaAtual=hA;
        if (mudouDia) { acum.diaAtual=dA; acum.mesAtual=mA; acum.anoAtual=aA; }
    }

    static unsigned long tParcial=0;
    if (agora-tParcial>=300000UL) {
        tParcial=agora;
        salvarDiaFlash(histIndiceAtual,histDiaAtual);
        salvarContadores();
        padroesSalvarSeSujo();
    }
}

// ═══ BLOCO 16 — PROTEÇÃO POR SOC MÍNIMO + AUTONOMIA ═══
bool bmsFresca() {
    return dadosBMS.valido && (millis() - dadosBMS.tUltimaDado < 30000UL);
}

void salvarConfigProtecao() {
    prefs.begin("rrfs_prot", false);
    prefs.putFloat("reserva", protecao.reservaPct);
    prefs.end();
}

void carregarConfigProtecao() {
    prefs.begin("rrfs_prot", true);
    protecao.reservaPct = prefs.getFloat("reserva", 15.0f);
    bool travada        = prefs.getBool ("ativa", false);
    prefs.end();
    if (protecao.reservaPct < 0.0f || protecao.reservaPct > 50.0f)
        protecao.reservaPct = 15.0f;
    protecao.ativa = travada;
    if (travada) adicionarLog("Prot: ATIVA restaurada do boot");
}

static void protSalvarEstado(bool ativa) {
    prefs.begin("rrfs_prot", false);
    prefs.putBool("ativa", ativa);
    prefs.end();
}

void atualizarProtecao() {
    static unsigned long tSemBMS = 0;
    const unsigned long LIBERA_SEM_BMS_MS = 1800000UL;   // 30 min sem BMS libera (0 = nunca libera)

    if (!cfgBMS.configurada) {
        if (protecao.ativa) { protecao.ativa = false; protSalvarEstado(false); }
        tSemBMS = 0;
        return;
    }

    unsigned long agora = millis();

    if (!bmsFresca()) {
        if (protecao.ativa) {
            if (tSemBMS == 0) tSemBMS = agora ? agora : 1;
            if (LIBERA_SEM_BMS_MS > 0 && agora - tSemBMS >= LIBERA_SEM_BMS_MS) {
                protecao.ativa = false;
                protSalvarEstado(false);
                tSemBMS = 0;
                adicionarLog("Prot: BMS 30min sem dados, liberado");
            }
        } else {
            tSemBMS = 0;
        }
        return;
    }
    tSemBMS = 0;

    float soc = dadosBMS.soc;
    if (!protecao.ativa) {
        if (soc <= protecao.reservaPct) {
            protecao.ativa = true;
            protSalvarEstado(true);
            snprintf(tempBuf, sizeof(tempBuf), "PROTECAO ON: SOC %.0f%% <= %.0f%%",
                     soc, protecao.reservaPct);
            adicionarLog(tempBuf);
        }
    } else {
        if (soc >= protecao.reservaPct + PROT_HISTERESE_PCT) {
            protecao.ativa = false;
            protSalvarEstado(false);
            snprintf(tempBuf, sizeof(tempBuf), "PROTECAO OFF: SOC %.0f%%", soc);
            adicionarLog(tempBuf);
        }
    }
}

EstimativaTempo calcularTempoRestante() {
    EstimativaTempo est = {false, 0, 0, false, 0.0f, 0.0f, 0.0f, false};

    if (!bmsFresca()) return est;

    float cap = dadosBanco.capacidadeTotal;
    if (cap < 1.0f) return est;

    float soc = dadosBMS.soc;
    est.ahDisp = cap * (soc - protecao.reservaPct) / 100.0f;
    if (est.ahDisp < 0.0f) est.ahDisp = 0.0f;
    est.ahFalta = cap * (100.0f - soc) / 100.0f;

    float i = sensores.correnteBateria;
    est.taxaA      = i;
    est.carregando = (i > 0.0f);

    if (fabsf(i) < 0.3f) return est;

    float ah;
    if (est.carregando) {
        ah = est.ahFalta;
    } else {
        if (est.ahDisp <= 0.0f) { est.naReserva = true; return est; }
        ah = est.ahDisp;
    }
    if (ah <= 0.0f) return est;

    float h = ah / fabsf(i);
    if (h > 999.0f) h = 999.0f;
    est.horas   = (int)h;
    est.minutos = (int)((h - est.horas) * 60.0f);
    est.valido  = true;
    return est;
}

// ═══ BLOCO 16B — SAÚDE DA BATERIA (capacidade por janela de SOC + resistência interna) ═══
// CAPACIDADE: integra a corrente do banco entre TRANSICOES de SOC; janela >= 20%, SOC 10..96%.
//   OBS: o SOC do BMS e um contador de Ah: mede coerencia BMS/shunt, nao o desgaste das celulas.
// RESISTENCIA: degrau de corrente >= 8 A entre dois quadros consecutivos do BMS.
//   R = dV/dI (mOhm). Mediana das ultimas 8. Referencia = mediana das 8 primeiras.
static const char* const SAUDE_TXT_GERAL[4] = {"Excelente", "Boa", "Atencao", "Degradada"};
static const char* const SAUDE_TXT_CAP[4]   = {"Excelente", "Boa", "Regular", "Degradada"};
static const char* const SAUDE_TXT_RI[4]    = {"Normal", "Levemente elevada", "Elevada", "Alta"};

static long saudeDias(int a, int m, int d) {
    if (m < 3) { m += 12; a--; }
    return (long)365 * a + a / 4 - a / 100 + a / 400 + (153 * m - 457) / 5 + d;
}

static float saudeMediana(const float* v, int n) {
    float t[12];
    if (n <= 0) return 0.0f;
    if (n > 12) n = 12;
    for (int i = 0; i < n; i++) t[i] = v[i];
    for (int i = 1; i < n; i++) {
        float k = t[i]; int j = i - 1;
        while (j >= 0 && t[j] > k) { t[j + 1] = t[j]; j--; }
        t[j + 1] = k;
    }
    return (n & 1) ? t[n / 2] : 0.5f * (t[n / 2 - 1] + t[n / 2]);
}

static float saudeNominal() {
    if (saude.nomManual > 1.0f) return saude.nomManual;
    return dadosBanco.capacidadeTotal;
}

static int saudeLvCap(float pct) { return pct >= 95.0f ? 0 : pct >= 85.0f ? 1 : pct >= 80.0f ? 2 : 3; }
static int saudeLvRi(float ratio) { return ratio <= 1.15f ? 0 : ratio <= 1.30f ? 1 : ratio <= 1.60f ? 2 : 3; }

static bool saudeCapPct(float& pct, float& capMed) {
    if (saude.nCap < 2) return false;
    int k = (saude.nCap < 5) ? saude.nCap : 5;
    float s[5], c[5];
    for (int i = 0; i < k; i++) {
        const CapMed& m = saude.cap[saude.nCap - 1 - i];
        s[i] = (m.nom > 1.0f) ? 100.0f * m.cap / m.nom : 0.0f;
        c[i] = m.cap;
    }
    pct    = saudeMediana(s, k);
    capMed = saudeMediana(c, k);
    return true;
}

static bool saudeTendencia(float& pctMes) {
    int n = saude.nCap;
    if (n < 4) return false;
    long d0 = saudeDias(saude.cap[0].ano, saude.cap[0].mes, saude.cap[0].dia);
    long d1 = saudeDias(saude.cap[n - 1].ano, saude.cap[n - 1].mes, saude.cap[n - 1].dia);
    if (d1 - d0 < 14) return false;
    float sx = 0, sy = 0, sxx = 0, sxy = 0;
    for (int i = 0; i < n; i++) {
        const CapMed& m = saude.cap[i];
        if (m.nom < 1.0f) return false;
        float x = (float)(saudeDias(m.ano, m.mes, m.dia) - d0);
        float y = 100.0f * m.cap / m.nom;
        sx += x; sy += y; sxx += x * x; sxy += x * y;
    }
    float den = n * sxx - sx * sx;
    if (fabsf(den) < 1e-3f) return false;
    pctMes = ((n * sxy - sx * sy) / den) * 30.0f;
    return true;
}

static bool saudeRiAtual(float& mohm) {
    if (saude.riN == 0) return false;
    mohm = saudeMediana(saude.riRing, saude.riN);
    return true;
}

void salvarSaudeSeSujo(bool forcar) {
    if (!saudeR.sujo) return;
    unsigned long agora = millis();
    if (!forcar && saudeR.tSalvo != 0 && agora - saudeR.tSalvo < 600000UL) return;
    saudeR.tSalvo = agora;
    prefs.begin(SAUDE_NS, false);
    prefs.putBytes("s", &saude, sizeof(saude));
    prefs.end();
    saudeR.sujo = false;
}

void carregarSaudeBateria() {
    memset(&saudeR, 0, sizeof(saudeR));
    saudeR.socAnt = -1;
    memset(&saude, 0, sizeof(saude));
    SaudeSalva tmp;
    prefs.begin(SAUDE_NS, true);
    size_t len = prefs.getBytes("s", &tmp, sizeof(tmp));
    prefs.end();
    if (len == sizeof(tmp) && tmp.ver == 1 && tmp.nCap <= SAUDE_N_CAP &&
        tmp.nDia <= SAUDE_N_RI_DIA && tmp.riN <= SAUDE_N_RI && tmp.riIdx < SAUDE_N_RI)
        saude = tmp;
    else
        saude.ver = 1;
    if (!(saude.nomManual >= 0.0f && saude.nomManual <= 2000.0f)) saude.nomManual = 0.0f;
    if (saude.nCap || saude.riTotal) {
        snprintf(tempBuf, sizeof(tempBuf), "Saude: %d medida(s) cap, %u medida(s) R",
                 (int)saude.nCap, (unsigned)saude.riTotal);
        adicionarLog(tempBuf);
    }
}

static void saudeAddCap(float cap, float nom, int delta) {
    CapMed m; memset(&m, 0, sizeof(m));
    struct tm t;
    if (obterTempoAtual(t)) { m.ano = t.tm_year + 1900; m.mes = t.tm_mon + 1; m.dia = t.tm_mday; }
    m.delta = (int8_t)delta; m.cap = cap; m.nom = nom;
    if (saude.nCap >= SAUDE_N_CAP) {
        memmove(&saude.cap[0], &saude.cap[1], sizeof(CapMed) * (SAUDE_N_CAP - 1));
        saude.nCap = SAUDE_N_CAP - 1;
    }
    saude.cap[saude.nCap++] = m;
    saudeR.sujo = true;
    salvarSaudeSeSujo(true);
    snprintf(tempBuf, sizeof(tempBuf), "Saude: cap %.1fAh (%.0f%%) janela %d%%",
             cap, 100.0f * cap / nom, delta);
    adicionarLog(tempBuf);
}

static void saudeCapAtualizar(unsigned long agora) {
    SaudeRun& r = saudeR;
    unsigned long dtMs = (r.tUlt == 0) ? 0 : agora - r.tUlt;
    r.tUlt = agora;

    bool fresca = dadosBMS.valido && (agora - dadosBMS.tUltimaDado < SAUDE_FRAME_MAX_MS);
    if (!fresca || dtMs > SAUDE_DT_MAX_MS) { r.janAtiva = false; r.socAnt = -1; return; }

    int soc = (int)(dadosBMS.soc + 0.5f);
    if (r.socAnt < 0) { r.socAnt = soc; return; }

    if (r.janAtiva) r.ahNet += sensores.correnteBateria * (float)dtMs / 3600000.0f;

    if (soc == r.socAnt) return;
    int salto = abs(soc - r.socAnt);
    r.socAnt = soc;

    if (salto > SAUDE_SOC_SALTO_MAX || soc < SAUDE_SOC_MIN || soc > SAUDE_SOC_MAX) {
        r.janAtiva = false;
        return;
    }
    if (!r.janAtiva || agora - r.tIni > SAUDE_JAN_MAX_MS) {
        r.janAtiva = true; r.socIni = soc; r.ahNet = 0.0f; r.tIni = agora;
        return;
    }

    int delta = soc - r.socIni;
    if (abs(delta) < SAUDE_JAN_MIN_PCT) return;

    float nom = saudeNominal();
    bool sinalOk = ((delta > 0) == (r.ahNet > 0.0f));
    if (nom > 1.0f && sinalOk) {
        float cap = r.ahNet / ((float)delta / 100.0f);
        if (cap >= 0.5f * nom && cap <= 1.3f * nom) saudeAddCap(cap, nom, abs(delta));
        else adicionarLog("Saude: medida de capacidade descartada");
    }
    r.socIni = soc; r.ahNet = 0.0f; r.tIni = agora;
}

static void saudeRiAmostra(float R, float dI) {
    saude.riRing[saude.riIdx] = R;
    saude.riIdx = (saude.riIdx + 1) % SAUDE_N_RI;
    if (saude.riN < SAUDE_N_RI) saude.riN++;
    if (saude.riTotal < 65000) saude.riTotal++;

    float med = saudeMediana(saude.riRing, saude.riN);
    if (!saude.riBaseOk && saude.riN >= SAUDE_N_RI) {
        saude.riBase = med; saude.riBaseOk = true;
        snprintf(tempBuf, sizeof(tempBuf), "Saude: referencia R = %.1f mOhm", med);
        adicionarLog(tempBuf);
    } else if (saude.riTotal <= SAUDE_N_RI) {
        snprintf(tempBuf, sizeof(tempBuf), "Saude: R=%.1f mOhm (dI %.0fA)", R, fabsf(dI));
        adicionarLog(tempBuf);
    }

    struct tm t;
    if (obterTempoAtual(t)) {
        int a = t.tm_year + 1900, m = t.tm_mon + 1, d = t.tm_mday;
        RiDia* u = saude.nDia ? &saude.dia[saude.nDia - 1] : nullptr;
        if (u && u->ano == a && u->mes == m && u->dia == d) {
            u->mohm = med;
        } else {
            if (saude.nDia >= SAUDE_N_RI_DIA) {
                memmove(&saude.dia[0], &saude.dia[1], sizeof(RiDia) * (SAUDE_N_RI_DIA - 1));
                saude.nDia = SAUDE_N_RI_DIA - 1;
            }
            RiDia& n = saude.dia[saude.nDia++];
            n.ano = a; n.mes = m; n.dia = d; n.mohm = med;
        }
    }
    saudeR.sujo = true;
}

static void saudeRiAtualizar(unsigned long agora) {
    SaudeRun& r = saudeR;
    if (!dadosBMS.valido) { r.nFr = 0; r.estRi = 0; return; }
    unsigned long tf = dadosBMS.tUltimaDado;
    if (tf == r.tUltFrame) return;
    r.tUltFrame = tf;

    float I = dadosBMS.corrente, V = dadosBMS.tensao;
    if (r.nFr > 0 && tf - r.t1 > RI_FRAME_GAP_MS) { r.nFr = 0; r.estRi = 0; }

    if (r.estRi == 1) {
        r.estRi = 0;
        float dI = r.posI - r.preI;
        if (fabsf(I - r.posI) <= fmaxf(RI_ESTAVEL_A, 0.15f * fabsf(dI))) {
            float R   = (r.posV - r.preV) / dI * 1000.0f;
            float soc = dadosBMS.soc;
            if (R >= RI_MIN_MOHM && R <= RI_MAX_MOHM && soc >= 10.0f && soc <= 98.0f)
                saudeRiAmostra(R, dI);
        }
    } else if (r.nFr >= 2) {
        if (fabsf(I - r.i1) >= RI_MIN_DI && fabsf(r.i1 - r.i2) <= RI_ESTAVEL_A) {
            r.preI = r.i1; r.preV = r.v1;
            r.posI = I;    r.posV = V;
            r.estRi = 1;
        }
    }
    r.i2 = r.i1; r.v2 = r.v1;
    r.i1 = I;    r.v1 = V;  r.t1 = tf;
    if (r.nFr < 2) r.nFr++;
}

void atualizarSaudeBateria() {
    if (otaAtivo || modoTeste) return;
    unsigned long agora = millis();
    saudeCapAtualizar(agora);
    saudeRiAtualizar(agora);
    salvarSaudeSeSujo(false);
}

// ═══ BLOCO 17 — INVERSOR UNICO: sempre ligado, monitorado, religa em falha ═══
// Garante que TODAS as saídas controladas estejam desligadas durante a proteção.
// Não confia na flag: lê o nível real do pino e corrige se divergir.
static void garantirRelesOffProtecao() {
    static unsigned long tUlt = 0;
    unsigned long agora = millis();
    if (tUlt != 0 && agora - tUlt < 2000UL) return;
    tUlt = agora ? agora : 1;

    struct Rele { uint8_t pino; bool inv; bool* flag; const char* nome; };
    Rele r[4] = {
        { PIN_RELE_INV_ALTA, cfgInv.invertReleInvBaixa,   &estados.invBaixa,   "Inversor"  },
        { PIN_RELE_LAMP_EXT,  cfgInv.invertReleLampExt,    &estados.lampExt,    "Claridade" },
        { PIN_RELE_LAMP_JARD, cfgInv.invertReleLampJardim, &estados.lampJardim, "Jardim"    },
        { PIN_RELE_FONTE,     cfgInv.invertReleFonte,      &estados.fonte,      "Fonte"     }
    };
    for (int i = 0; i < 4; i++) {
        int nivelOff = r[i].inv ? HIGH : LOW;
        bool pinoErrado = (digitalRead(r[i].pino) != nivelOff);
        if (pinoErrado || *r[i].flag) {
            digitalWrite(r[i].pino, nivelOff);
            *r[i].flag = false;
            snprintf(tempBuf, sizeof(tempBuf), "Prot: %s forcado OFF%s", r[i].nome,
                     pinoErrado ? " (pino divergia)" : "");
            adicionarLog(tempBuf);
        }
    }
}

// O inversor so e liberado depois do assistente (WiFi salvo) e fora da calibracao
static inline bool inversorLiberado() { return existeWiFiConfig() && !calibAtiva(); }

// Fica LIGADO o tempo todo. Falha (sem AC): espera 30 s, pausa 5 s com rele OFF e religa,
// sem limite de tentativas. O log detalha so as 3 primeiras falhas (depois 1 a cada 10).
void maquinaInvBaixa() {
    if (modoTeste || otaAtivo) return;
    unsigned long agora = millis();
    static bool veioDeLigadoB = false;
    static unsigned long tReafirma = 0;

    if (!sistemaEstabilizado && agora - tInicioSistema >= 120000UL) {
        sistemaEstabilizado = true;
        adicionarLog("Inversor: sistema estabilizado");
    }

    // Reafirma o pino com o estado esperado (protege contra glitch/perda de status)
    if (agora - tReafirma >= 5000UL) {
        tReafirma = agora;
        releSet(PIN_RELE_INV_ALTA, cfgInv.invertReleInvBaixa, estados.invBaixa);
    }

    if (protecao.ativa) {
        bool estavaLigado = estados.invBaixa;
        garantirRelesOffProtecao();
        if (estavaLigado) adicionarLog("Inversor: OFF protecao (reserva)");
        if (maqBaixa.estado != INV_A_DESLIGADO) { maqBaixa.estado = INV_A_DESLIGADO; maqBaixa.tInicioEstado = agora; }
        veioDeLigadoB = false; maqBaixa.tentativas = 0;
        return;
    }

    if (!inversorLiberado()) {                  // configuracao inicial ou calibracao
        if (estados.invBaixa) desligarInvBaixa();
        maqBaixa.estado = INV_A_DESLIGADO; maqBaixa.tInicioEstado = agora;
        maqBaixa.tentativas = 0; veioDeLigadoB = false;
        return;
    }

    if (!sistemaEstabilizado) {                 // janela de boot: liga direto
        if (!estados.invBaixa) {
            ligarInvBaixa();
            maqBaixa.estado = INV_A_LIGADO; maqBaixa.tInicioEstado = agora;
            adicionarLog("Inversor: ON (boot)");
        }
        return;
    }

    switch (maqBaixa.estado) {
        case INV_A_DESLIGADO:
            ligarInvBaixa();
            veioDeLigadoB = false;
            maqBaixa.estado = INV_A_DIAG_AGUARDA; maqBaixa.tInicioEstado = agora; maqBaixa.tentativas = 0;
            adicionarLog("Inversor: ligou, aguardando AC");
            break;

        case INV_A_LIGADO:
            if (!estados.invBaixa) { ligarInvBaixa(); adicionarLog("Inversor: status perdido, religado"); }
            if (!acBaixaPresente()) {
                veioDeLigadoB = true;
                maqBaixa.estado = INV_A_DIAG_AGUARDA; maqBaixa.tInicioEstado = agora;
                adicionarLog("Inversor: AC perdido, aguardando 30s");
            }
            break;

        case INV_A_DIAG_AGUARDA: {
            if (!estados.invBaixa) ligarInvBaixa();
            unsigned long limite = veioDeLigadoB ? ALTA_PERDEU_AC_MS : ALTA_AGUARDA_AC_MS;
            if (acBaixaPresente()) {
                maqBaixa.estado = INV_A_LIGADO; maqBaixa.tInicioEstado = agora;
                maqBaixa.tentativas = 0; maqBaixa.totalLigadas++; veioDeLigadoB = false;
                adicionarLog("Inversor: AC OK, LIGADO");
            } else if (agora - maqBaixa.tInicioEstado >= limite) {
                desligarInvBaixa();
                maqBaixa.estado = INV_A_DIAG_OFF; maqBaixa.tInicioEstado = agora;
                if (maqBaixa.tentativas < 255) maqBaixa.tentativas++;
                maqBaixa.totalFalhas++;
                if (maqBaixa.tentativas <= DIAG_MAX_TENTATIVAS || maqBaixa.tentativas % 10 == 0) {
                    snprintf(tempBuf, sizeof(tempBuf), "Inversor: sem AC %lus, religando (falha %d)",
                             limite / 1000UL, (int)maqBaixa.tentativas);
                    adicionarLog(tempBuf);
                }
            }
            break;
        }

        case INV_A_DIAG_OFF:
            if (agora - maqBaixa.tInicioEstado >= ALTA_PAUSA_OFF_MS) {
                ligarInvBaixa();
                veioDeLigadoB = false;
                maqBaixa.estado = INV_A_DIAG_AGUARDA; maqBaixa.tInicioEstado = agora;
            }
            break;
    }
}

// ═══ BLOCO 18 — PADRÕES DE CONSUMO (v2.0: deteccao direta, inversor unico) ═══
//  - Inversor unico: a corrente da casa = base estavel (luz, TV, roteador...) + eventos
//    temporarios (forno, compressor...). EVENTO = corrente acima da base por >= 6 s.
//  - Mudanca duradoura (> 30 s) abaixo/acima e carga nova: a base se ajusta.
//  - Inversor sem AC / desligado / calibrando: nada e aprendido.
//  - Sobra solar: so observa. Energia do evento: Ah = A medio x duracao / 3600.
//  - Reconhecimento por APROXIMACAO: corrente +-0,5 A (ou 20%) e duracao ~2x.
//  Armazenamento: 30 dias em RAM (padHist) salvos em LittleFS (/pad30.bin).

// Bateria cheia e painel cobrindo a casa: o consumo vem da SOBRA dos paineis (nao-static: usado pela previsao)
bool sobraSolarAgora() {
    static unsigned long tUltOk = 0, tIni = 0;
    unsigned long agora = millis();
    if (!bmsFresca() || protecao.ativa || modoTeste || otaAtivo || calibAtiva()) { tUltOk = tIni = 0; return false; }

    bool cond = dadosBMS.soc >= EXC_SOC_CONF_MANTEM_PCT &&
                sensores.correntePainel >= EXC_PAINEL_MIN_A &&
                sensores.correnteBateria >  -EXC_BAT_DESC_ENTRADA_A &&
                sensores.correnteBateria <=  EXC_BAT_CARGA_ZERO_A;
    if (cond) { if (!tIni) tIni = agora ? agora : 1; tUltOk = agora ? agora : 1; }
    else if (tUltOk && agora - tUltOk >= 20000UL) { tIni = 0; tUltOk = 0; }
    return tIni && tUltOk && (agora - tIni >= 30000UL) && (agora - tUltOk < 20000UL);
}

static inline DiaPadroes& padHoje() { return padHist[histIndiceAtual % HIST_DIAS]; }

static void padLimparSlot(DiaPadroes& p, uint16_t a, uint8_t m, uint8_t d) {
    memset(&p, 0, sizeof(p));
    p.ano = a; p.mes = m; p.dia = d;
    memset(p.base, 255, sizeof(p.base));
}

struct PadHdr { uint32_t magic; uint16_t ver; uint16_t tam; uint32_t crc; };

static uint32_t padCrc(const uint8_t* d, size_t n) {
    uint32_t c = 0xFFFFFFFFUL;
    for (size_t i = 0; i < n; i++) {
        c ^= d[i];
        for (int b = 0; b < 8; b++) c = (c & 1) ? (c >> 1) ^ 0xEDB88320UL : (c >> 1);
    }
    return ~c;
}

void padFsIniciar() {
    padFsOk = LittleFS.begin(true);
    if (!padFsOk) {
        adicionarLog("Padroes: LittleFS FALHOU (so RAM). Use particao com SPIFFS");
        return;
    }
    snprintf(tempBuf, sizeof(tempBuf), "Padroes: FS %uK de %uK usados",
             (unsigned)(LittleFS.usedBytes() / 1024), (unsigned)(LittleFS.totalBytes() / 1024));
    adicionarLog(tempBuf);
}

static bool padLerArquivo(const char* nome) {
    if (!LittleFS.exists(nome)) return false;
    File f = LittleFS.open(nome, "r");
    if (!f) return false;
    PadHdr h; memset(&h, 0, sizeof(h));
    bool ok = (f.size() == sizeof(PadHdr) + sizeof(padHist)) &&
              f.read((uint8_t*)&h, sizeof(h)) == sizeof(h) &&
              h.magic == PAD_MAGIC && h.tam == sizeof(DiaPadroes);
    if (ok) ok = (f.read((uint8_t*)padHist, sizeof(padHist)) == sizeof(padHist));
    f.close();
    if (ok && padCrc((const uint8_t*)padHist, sizeof(padHist)) != h.crc) ok = false;
    return ok;
}

void padCarregarArquivo() {
    for (int i = 0; i < HIST_DIAS; i++) padLimparSlot(padHist[i], 0, 0, 0);
    if (!padFsOk) return;
    bool ok = padLerArquivo(PAD_ARQ);
    if (!ok) ok = padLerArquivo(PAD_ARQ_TMP);
    if (!ok) {
        for (int i = 0; i < HIST_DIAS; i++) padLimparSlot(padHist[i], 0, 0, 0);
        adicionarLog("Padroes: sem arquivo valido, inicio limpo");
        return;
    }
    int n = 0;
    for (int i = 0; i < HIST_DIAS; i++) if (padHist[i].ano) n++;
    snprintf(tempBuf, sizeof(tempBuf), "Padroes: %d dia(s) carregados", n);
    adicionarLog(tempBuf);
}

void padroesSalvarSeSujo(bool forcar) {
    if (!padFsOk) return;
    if (!padSujo && !forcar) return;
    static bool avisou = false;

    File f = LittleFS.open(PAD_ARQ_TMP, "w");
    if (!f) {
        if (!avisou) { avisou = true; adicionarLog("Padroes: falha abrir arquivo"); }
        return;
    }
    PadHdr h;
    h.magic = PAD_MAGIC; h.ver = 1; h.tam = sizeof(DiaPadroes);
    h.crc = padCrc((const uint8_t*)padHist, sizeof(padHist));
    size_t w = f.write((const uint8_t*)&h, sizeof(h));
    w += f.write((const uint8_t*)padHist, sizeof(padHist));
    f.close();
    if (w != sizeof(h) + sizeof(padHist)) {
        LittleFS.remove(PAD_ARQ_TMP);
        if (!avisou) { avisou = true; adicionarLog("Padroes: gravacao incompleta (FS cheio?)"); }
        return;
    }
    LittleFS.remove(PAD_ARQ);
    if (!LittleFS.rename(PAD_ARQ_TMP, PAD_ARQ)) {
        if (!avisou) { avisou = true; adicionarLog("Padroes: falha no rename"); }
        return;
    }
    padSujo = false;
}

void padroesApagarTudo() {
    for (int i = 0; i < HIST_DIAS; i++) padLimparSlot(padHist[i], 0, 0, 0);
    memset(padCl, 0, sizeof(padCl));
    padNCl = 0; padDias = 0; padHorasCob = 0; padSujo = false;
    memset(&pad, 0, sizeof(pad));
    if (padFsOk) { LittleFS.remove(PAD_ARQ); LittleFS.remove(PAD_ARQ_TMP); }
    plano.usaPadroes = false;
    memset(plano.evAbs, 0, sizeof(plano.evAbs));
    memset(plano.baseOk, 0, sizeof(plano.baseOk));
    memset(plano.baseP, 0, sizeof(plano.baseP));
    plano.evRestAh = 0;
}

void padroesSincronizarDia(uint16_t a, uint8_t m, uint8_t d) {
    DiaPadroes& p = padHoje();
    if (p.ano == a && p.mes == m && p.dia == d) return;
    padLimparSlot(p, a, m, d);
    for (int c = 0; c < PAD_CLUSTERS; c++) padCl[c].feitos = 0;
    plano.horaPerfil = 255;
    padSujo = true;
}

int padAchaCluster(float media, float durS, bool criar) {
    int best = -1; float bd = 1e9f;
    for (int c = 0; c < padNCl; c++) {
        if (!padCl[c].valido) continue;
        float ta = fmaxf(0.5f, 0.20f * padCl[c].cA);
        float da = fabsf(media - padCl[c].cA) / ta;
        float dd = fabsf(logf(fmaxf(durS, 1.0f) / fmaxf(padCl[c].cDur, 1.0f))) / 0.7f;
        if (da <= 1.0f && dd <= 1.0f && (da + dd) < bd) { bd = da + dd; best = c; }
    }
    if (best >= 0 || !criar) return best;

    if (padNCl < PAD_CLUSTERS) {
        ClusterPad& n = padCl[padNCl];
        memset(&n, 0, sizeof(n));
        n.valido = true; n.cA = media; n.cDur = durS;
        return padNCl++;
    }
    for (int c = 0; c < padNCl; c++) {
        float da = fabsf(media - padCl[c].cA) / fmaxf(0.5f, 0.20f * padCl[c].cA);
        float dd = fabsf(logf(fmaxf(durS, 1.0f) / fmaxf(padCl[c].cDur, 1.0f))) / 0.7f;
        if (da + dd < bd) { bd = da + dd; best = c; }
    }
    return best;
}

static void padAcumulaEvento(const EvPadrao& e, float w) {
    float media = e.mediaDA / 10.0f;
    float dur   = (float)e.durS;
    int ci = padAchaCluster(media, dur, true);
    if (ci < 0) return;
    ClusterPad& c = padCl[ci];
    float eAh = media * dur / 3600.0f;
    float nw  = c.wSum + w;
    c.cA       = (c.cA * c.wSum + media * w) / nw;
    c.cDur     = (c.cDur * c.wSum + dur * w) / nw;
    c.eAh      = (c.eAh * c.wSum + eAh * w) / nw;
    c.solarPct = (c.solarPct * c.wSum + e.solarPct * w) / nw;
    if (e.picoA > c.picoA) c.picoA = e.picoA;
    c.wSum = nw;
    c.hist[(e.iniMin / 60) % 24] += w;
}

static void padAdicionarEvento(const EvPadrao& e) {
    DiaPadroes& p = padHoje();
    if (p.ano == 0) {
        static bool av = false;
        if (!av) { av = true; adicionarLog("Padroes: slot do dia nao sincronizado"); }
        return;
    }
    if (p.n < PAD_EV_DIA_MAX) {
        p.ev[p.n++] = e;
    } else {
        int mi = 0; uint32_t me = 0xFFFFFFFFUL;
        for (int k = 0; k < PAD_EV_DIA_MAX; k++) {
            uint32_t en = (uint32_t)p.ev[k].mediaDA * p.ev[k].durS;
            if (en < me) { me = en; mi = k; }
        }
        uint32_t ne = (uint32_t)e.mediaDA * e.durS;
        if (ne > me) p.ev[mi] = e;
        if (p.perdidos < 255) p.perdidos++;
    }
    padSujo = true;
    int c = padAchaCluster(e.mediaDA / 10.0f, (float)e.durS, false);
    if (c >= 0 && padCl[c].feitos < 250) padCl[c].feitos++;
}

static void padDescartaEvento() { pad.emEvento = false; pad.tAbaixo = 0; pad.tSub = 0; }

static void padFinalizarEvento(unsigned long fimMs) {
    float durS = (float)(fimMs - pad.tIni) / 1000.0f;
    padDescartaEvento();
    if (durS < PAD_MIN_DUR_S) return;
    float media = pad.somaAs / durS;
    if (media < PAD_MIN_MEDIA_A) return;

    EvPadrao e;
    e.iniMin   = pad.iniMin;
    e.durS     = (durS > 65535.0f) ? 65535 : (uint16_t)durS;
    float md   = media * 10.0f; if (md > 65535.0f) md = 65535.0f;
    e.mediaDA  = (uint16_t)md;
    e.picoA    = (pad.pico > 255.0f) ? 255 : (uint8_t)(pad.pico + 0.5f);
    float sp   = 100.0f * pad.solarAs / durS; if (sp > 100.0f) sp = 100.0f;
    e.solarPct = (uint8_t)sp;
    padAdicionarEvento(e);

    if (media >= 4.0f || durS >= 300.0f) {
        snprintf(tempBuf, sizeof(tempBuf), "Padrao: +%.1fA %lus %02u:%02u (%.2fAh)",
                 media, (unsigned long)durS, e.iniMin / 60, e.iniMin % 60, media * durS / 3600.0f);
        adicionarLog(tempBuf);
    }
}

// Fecha a hora que acabou: grava base, consumo da sobra e marca a hora como monitorada
static void padFecharHora() {
    bool ok = pad.hSlotOk;
    if (ok) {
        DiaPadroes& hd = padHist[pad.hSlot % HIST_DIAS];
        if (hd.ano == pad.hAno && hd.mes == pad.hMes && hd.dia == pad.hDia) {
            uint8_t h = pad.hHora % 24;
            if (pad.hN >= 30) {
                float m = pad.hSoma / pad.hN * 10.0f;
                if (m < 0.0f) m = 0.0f;
                if (m > 254.0f) m = 254.0f;
                hd.base[h] = (uint8_t)(m + 0.5f);
                hd.flut = (uint8_t)fminf(255.0f, pad.dev * 10.0f);
            }
            if (pad.sobAh > 0.0f) {
                float v = hd.sob[h] + pad.sobAh * 10.0f;
                if (v > 255.0f) v = 255.0f;
                hd.sob[h] = (uint8_t)(v + 0.5f);
            }
            if (pad.hAtivoS >= PAD_COB_MIN_S) hd.cob |= (1UL << h);
            padSujo = true;
        }
    }
    pad.hSoma = 0; pad.hN = 0; pad.sobAh = 0.0f; pad.hAtivoS = 0.0f;
    pad.hSlotOk = false;
}

static uint8_t ilumMaskAtual() {
    return (estados.lampExt ? 1 : 0) | (estados.lampJardim ? 2 : 0) | (estados.fonte ? 4 : 0);
}

// Detector em tempo real (1x/s)
void atualizarPadroes() {
    unsigned long agora = millis();
    if (pad.tUlt != 0 && agora - pad.tUlt < 1000UL) return;
    float dt = (pad.tUlt == 0) ? 1.0f : (float)(agora - pad.tUlt) / 1000.0f;
    if (dt > 5.0f) dt = 5.0f;
    pad.tUlt = agora;

    if (modoTeste || otaAtivo || !bmsFresca()) { padDescartaEvento(); return; }
    bool relogioOK = cfgTempo.ntpAtivo && ntpSincronizado;
    struct tm t;
    if (!relogioOK || acum.ultimoAcum == 0 || !obterTempoAtual(t)) return;

    float x = sensores.correnteCasa;
    uint8_t mask = ilumMaskAtual();
    if (!pad.iniciado) {
        pad.xs = x; pad.base = x; pad.dev = 0.3f; pad.curta = x;
        pad.lmAnt = mask; pad.invAnt = estados.invBaixa;
        pad.hHora = t.tm_hour; pad.hSlotOk = false;
        pad.iniciado = true;
        return;
    }
    pad.xs    += 0.4f * (x - pad.xs);
    pad.curta += (dt / (15.0f + dt)) * (x - pad.curta);

    if ((uint8_t)t.tm_hour != pad.hHora) { padFecharHora(); pad.hHora = t.tm_hour; }

    DiaPadroes& hj = padHoje();
    if (hj.ano != (uint16_t)(t.tm_year + 1900) || hj.mes != (uint8_t)(t.tm_mon + 1) ||
        hj.dia != (uint8_t)t.tm_mday) return;
    if (!pad.hSlotOk) {
        pad.hSlot = histIndiceAtual % HIST_DIAS;
        pad.hAno = hj.ano; pad.hMes = hj.mes; pad.hDia = hj.dia;
        pad.hSlotOk = true;
    }

    // Inversor desligado / sem AC / calibrando / medindo cargas: corrente da casa nao vale nada
    if (!estados.invBaixa || !acBaixaPresente() || calibAtiva() || ilumCalAtiva()) {
        pad.lmAnt = mask; pad.invAnt = estados.invBaixa;
        pad.medLamp = false; pad.fimIgnora = false; pad.tDesv = 0;
        padDescartaEvento();
        pad.ignoraAte = agora + 20000UL;
        return;
    }

    // SOBRA SOLAR: monitora, mas nao aprende
    if (sobraSolarAgora()) {
        if (!pad.sobraAnt) { pad.sobraAnt = true; adicionarLog("Padroes: sobra solar, aprendizado pausado"); }
        pad.hAtivoS += dt;
        float extra = pad.xs - pad.base;
        if (extra > 0.0f) pad.sobAh += extra * dt / 3600.0f;
        if (pad.xs < pad.base) pad.base += (dt / (PAD_TAU_BASE_S + dt)) * (pad.xs - pad.base);
        pad.lmAnt = mask; pad.invAnt = estados.invBaixa;
        pad.medLamp = false; pad.fimIgnora = false; pad.tDesv = 0;
        padDescartaEvento();
        pad.ignoraAte = agora + 20000UL;
        return;
    }
    if (pad.sobraAnt) { pad.sobraAnt = false; adicionarLog("Padroes: sobra terminou, aprendizado retomado"); }

    // Degrau de base: lampada/fonte/inversor mudou de estado
    uint8_t mud = mask ^ pad.lmAnt;
    bool invMud = (estados.invBaixa != pad.invAnt);
    if (mud || invMud) {
        bool unico = mud && ((mud & (mud - 1)) == 0);          // exatamente 1 carga mudou
        bool limpo = unico && !invMud && !pad.emEvento && agora >= pad.ignoraAte;
        pad.medLamp = limpo; pad.refOk = false;
        if (limpo) {
            pad.medQual   = (mud == 1) ? 0 : (mud == 2) ? 1 : 2;
            pad.baseAntes = pad.base;
            pad.lampLigou = (mask & mud) != 0;
        }
        pad.ignoraAte = agora + PAD_IGNORA_MS;
        pad.fimIgnora = true;
        pad.lmAnt = mask; pad.invAnt = estados.invBaixa;
        pad.tDesv = 0;
        padDescartaEvento();
    }

    if (agora < pad.ignoraAte) {
        if (pad.medLamp && !pad.refOk && (long)(pad.ignoraAte - agora) <= 15000L) { pad.ref = pad.curta; pad.refOk = true; }
        return;
    }
    if (pad.fimIgnora) {
        pad.fimIgnora = false;
        if (pad.medLamp && pad.refOk && fabsf(pad.curta - pad.ref) < 0.3f) {
            float delta = pad.lampLigou ? (pad.curta - pad.baseAntes) : (pad.baseAntes - pad.curta);
            if (delta >= 0.2f && delta <= 15.0f) ilumVerificaPassivo(pad.medQual, delta);
        }
        pad.medLamp = false;
        pad.base = pad.curta; pad.xs = pad.curta;
        return;
    }

    pad.hAtivoS += dt;
    float thr = fmaxf(PAD_MIN_THR_A, PAD_K_DEV * pad.dev);

    if (!pad.emEvento) {
        // Deteccao direta: corrente acima da base por PAD_CONF_S segundos
        if (pad.xs > pad.base + thr) {
            if (pad.tSub == 0) pad.tSub = agora;
            if (agora - pad.tSub >= PAD_CONF_S * 1000UL) {
                pad.emEvento = true;
                pad.tIni     = pad.tSub;
                pad.tAbaixo  = 0;
                pad.pico     = pad.xs - pad.base;
                pad.somaAs   = (pad.xs - pad.base) * PAD_CONF_S;
                pad.solarAs  = 0;
                int mi = t.tm_hour * 60 + t.tm_min - (int)((agora - pad.tSub) / 60000UL);
                if (mi < 0) mi += 1440;
                pad.iniMin   = (uint16_t)mi;
            }
        } else {
            pad.tSub = 0;
        }

        if (!pad.emEvento) {
            float a = dt / (PAD_TAU_BASE_S + dt);
            float d = pad.xs - pad.base;
            if (d > thr) {
                pad.tDesv = 0;                       // subindo: base congelada ate confirmar
            } else if (d < -thr) {                   // caiu e ficou: nova base (30 s)
                if (pad.tDesv == 0) pad.tDesv = agora;
                if (agora - pad.tDesv >= PAD_SNAP_MS) { pad.base = pad.curta; pad.tDesv = 0; }
            } else {
                pad.tDesv = 0;
                pad.dev  += a * (fabsf(d) - pad.dev);
                pad.base += a * d;
            }
            pad.hSoma += pad.base - ilumConsumoLigado();
            pad.hN++;
        }
    } else {
        float extra = pad.xs - pad.base; if (extra < 0.0f) extra = 0.0f;
        pad.somaAs += extra * dt;
        if (extra > pad.pico) pad.pico = extra;
        if (sensores.correntePainel > 0.3f && sensores.correntePainel >= pad.xs * 0.9f) pad.solarAs += dt;

        float endThr = fmaxf(0.5f, thr * 0.5f);
        if (extra < endThr) {
            if (pad.tAbaixo == 0) pad.tAbaixo = agora;
            if (agora - pad.tAbaixo >= PAD_FIM_S * 1000UL) { padFinalizarEvento(pad.tAbaixo); return; }
        } else {
            pad.tAbaixo = 0;
        }
        if (agora - pad.tIni > PAD_MAX_EVENTO_S) {
            padDescartaEvento();
            pad.base = pad.xs;
            adicionarLog("Padrao: carga fixa longa, nova base");
        }
    }
}

// Aprendizado (1x por hora)
void padroesRecalcular() {
    float somaP[24], somaB[24], wB[24], covW[24];
    uint8_t nP[24];
    for (int h = 0; h < 24; h++) { somaP[h] = somaB[h] = wB[h] = covW[h] = 0; nP[h] = 0; }
    memset(padCl, 0, sizeof(padCl));
    padNCl = 0;

    int diasPad = 0, usados = 0, horasCob = 0;
    int dias = (histTotalDias > HIST_DIAS) ? HIST_DIAS : histTotalDias;

    for (int i = dias - 1; i >= 0; i--) {
        RegistroDia d; bool ok;
        int slot = ((int)histIndiceAtual - i + HIST_DIAS) % HIST_DIAS;
        if (i == 0) { d = histDiaAtual; ok = true; }
        else ok = carregarDiaFlash(slot, d);
        if (!ok || !d.valido) continue;
        usados++;

        const DiaPadroes& p = padHist[slot];
        bool pOk = (p.ano == d.ano && p.mes == d.mes && p.dia == d.dia);

        for (int h = 0; h < 24; h++) {
            float v = d.horas[h].casaAh;
            if (pOk) v -= p.sob[h] / 10.0f;
            if (v > 0.05f) { somaP[h] += v; nP[h]++; }
        }
        if (!pOk || p.cob == 0) { esp_task_wdt_reset(); continue; }

        float w = powf(PAD_DIAS_PESO, (float)i);
        diasPad++;
        for (int h = 0; h < 24; h++) {
            if (p.cob & (1UL << h)) { covW[h] += w; horasCob++; }
            if (p.base[h] != 255)   { somaB[h] += w * p.base[h] / 10.0f; wB[h] += w; }
        }
        for (int k = 0; k < p.n && k < PAD_EV_DIA_MAX; k++) {
            int hs = (p.ev[k].iniMin / 60) % 24;
            if (p.cob & (1UL << hs)) padAcumulaEvento(p.ev[k], w);
        }
        esp_task_wdt_reset();
    }

    plano.horaPico = -1; plano.picoA = 0.0f;
    for (int h = 0; h < 24; h++) {
        plano.perfilOk[h] = (nP[h] > 0);
        plano.perfil[h]   = nP[h] ? somaP[h] / nP[h] : 0.0f;
        if (plano.perfilOk[h] && plano.perfil[h] > plano.picoA) {
            plano.picoA = plano.perfil[h]; plano.horaPico = h;
        }
        plano.baseOk[h] = (wB[h] > 0);
        plano.baseP[h]  = wB[h] > 0 ? somaB[h] / wB[h] : 0.0f;
    }
    plano.usaHistorico = (usados > 0);

    int j = 0;
    for (int c = 0; c < padNCl; c++) {
        ClusterPad& k = padCl[c];
        float por = 0.0f;
        for (int h = 0; h < 24; h++) {
            k.rate[h] = (covW[h] > 0.0f) ? k.hist[h] / covW[h] : 0.0f;
            por += k.rate[h];
        }
        k.porDia = por;
        if (por < PAD_PORDIA_MIN) continue;
        if (j != c) padCl[j] = padCl[c];
        j++;
    }
    for (int c = j; c < padNCl; c++) memset(&padCl[c], 0, sizeof(ClusterPad));
    padNCl = j;
    padDias = diasPad;
    padHorasCob = horasCob;
    plano.usaPadroes = (horasCob >= PAD_MIN_HORAS_APR);

    DiaPadroes& hj = padHoje();
    for (int k = 0; k < hj.n && k < PAD_EV_DIA_MAX; k++) {
        int c = padAchaCluster(hj.ev[k].mediaDA / 10.0f, (float)hj.ev[k].durS, false);
        if (c >= 0 && padCl[c].feitos < 250) padCl[c].feitos++;
    }

    snprintf(tempBuf, sizeof(tempBuf), "Padroes: %dd %dh cob, %d tipo(s)", diasPad, horasCob, (int)padNCl);
    adicionarLog(tempBuf);
}

// espalha a energia (Ah) de uma ocorrencia pelas horas que ela cobre (max 6 h)
static void padAddEv(float* arr, int absH, float ah, float durS) {
    int nh = (int)ceilf(durS / 3600.0f);
    if (nh < 1) nh = 1;
    if (nh > 6) nh = 6;
    float parte = ah / nh;
    for (int k = 0; k < nh; k++) {
        int idx = absH + k;
        if (idx >= 0 && idx < 72) arr[idx] += parte;
    }
}

// Previsão de eventos em Ah: taxa por hora x energia de cada padrao.
void padroesPrever(int hAgora, int minAgora) {
    for (int i = 0; i < 72; i++) plano.evAbs[i] = 0.0f;
    plano.evRestAh = 0.0f;
    if (!plano.usaPadroes) return;
    if (hAgora < 0) hAgora = 0;
    if (hAgora > 23) hAgora = 23;
    if (minAgora < 0) minAgora = 0;
    if (minAgora > 59) minAgora = 59;
    float fracAgora = (60 - minAgora) / 60.0f;

    for (int c = 0; c < padNCl; c++) {
        ClusterPad& k = padCl[c];
        k.restHoje = 0.0f;
        if (!k.valido || k.porDia < PAD_PORDIA_MIN) continue;
        for (int h = hAgora; h < 24; h++) {
            float occ = k.rate[h];
            if (occ <= 0.0f) continue;
            padAddEv(plano.evAbs, h, occ * k.eAh, k.cDur);
            k.restHoje += (h == hAgora) ? occ * fracAgora : occ;
        }
        for (int d = 1; d <= 2; d++)
            for (int h = 0; h < 24; h++) {
                float occ = k.rate[h];
                if (occ > 0.0f) padAddEv(plano.evAbs, d * 24 + h, occ * k.eAh, k.cDur);
            }
    }
    plano.evRestAh = plano.evAbs[hAgora] * fracAgora;
    for (int h = hAgora + 1; h < 24; h++) plano.evRestAh += plano.evAbs[h];
}

// ═══ BLOCOS 19/20 — REMOVIDOS NA v2.0 (excesso solar que ligava Inv.Alta / maquina do Inv.Alta) ═══

// ═══ BLOCO 21 — PLANEJADOR DE ENERGIA (padrões em Ah + previsão solar + 3 cargas externas) ═══
// consumo(h) = base(h) + eventos esperados(h) [Ah] + claridade(h) + jardim(h) + fonte(24 h)
// Ordem de corte: 1) jardim  2) fonte  3) claridade  4) economizar
// nivelConf: 0 tudo ok | 1 jardim off | 2 +fonte off | 3 +claridade off | 4 economizar
void carregarPlanoEnergia() {
    memset(&plano, 0, sizeof(plano));
    plano.verConf    = -1;
    plano.verPend    = -1;
    plano.horaPerfil = 255;
    plano.horaPico   = -1;
    plano.com.excH = plano.sem.excH = -1;
    prefs.begin("rrfs_plano", true);
    plano.lampA = prefs.getFloat("lamp_a2", 0.0f);      // migracao: carregarConfigIlum() assume
    prefs.end();
    if (plano.lampA < 0.0f || plano.lampA > 15.0f) plano.lampA = 0.0f;
}

void salvarPlanoEnergia() {
    prefs.begin("rrfs_plano", false);
    prefs.putFloat("lamp_a2", plano.lampA);
    prefs.end();
}

static float lampFracHora(int h, float gerRaw) {          // CLARIDADE
    if (gerRaw > 0.5f) return 0.0f;
    int lig = LAMP_EXT_HORA_LIGA, des = ilumCfg.clarDesligaMin;
    int desH = des / 60;
    float resto = (des % 60) / 60.0f;
    if (desH >= lig) {                                    // desliga antes da meia-noite
        if (h >= lig && h < desH) return 1.0f;
        return (h == desH) ? resto : 0.0f;
    }
    if (h >= lig || h < desH) return 1.0f;                // desliga de madrugada
    return (h == desH) ? resto : 0.0f;
}

static float lampFracHoraJ(int h, float gerRaw) {         // JARDIM
    if (gerRaw > 0.5f) return 0.0f;
    int lig = LAMP_JARD_HORA_LIGA, des = ilumCfg.jardDesligaH;
    bool on = (des > lig) ? (h >= lig && h < des) : (h >= lig || h < des);
    return on ? 1.0f : 0.0f;
}

// Horizonte dinamico: ate o fim do sol do PROXIMO dia (nao olha a 2a noite).
static int planoHorizonte(int horaAgora, int idx) {
    int fase = (horaAgora >= 6 && horaAgora < 16) ? 0 : 1;
    for (int i = 0; i < PLANO_HORIZONTE_H; i++) {
        int   h   = (horaAgora + i) % 24;
        float g   = (idx + i < PREV_TOTAL_HORAS) ? previsao.ahPrevisto[idx + i] : 0.0f;
        bool  sol = (g > 0.5f);
        if (fase == 0) {
            if (h >= 16 && !sol) fase = 1;
        } else if (fase == 1) {
            if (sol && h >= 5 && h < 16) fase = 2;
        } else {
            if (!sol && h >= 16) return (i < 6) ? 6 : i;
        }
    }
    return PLANO_HORIZONTE_H;
}

// Cache do horizonte: calculado 1x por ciclo (5 s) e reaproveitado pelas 4 simulacoes
struct PlanoCache {
    int   nH;
    float base[PLANO_HORIZONTE_H], ev[PLANO_HORIZONTE_H], ger[PLANO_HORIZONTE_H];
    float lfC[PLANO_HORIZONTE_H],  lfJ[PLANO_HORIZONTE_H];
};
static PlanoCache pc;

void planoPrepararCache(int horaAgora, int idx) {
    float aC = ilumCfg.claridade ? plano.lampA  : 0.0f;
    float aJ = ilumCfg.jardim    ? plano.jardA  : 0.0f;
    float aF = ilumCfg.fonte     ? plano.fonteA : 0.0f;

    float fEsc = 1.0f;
    if (plano.usaPadroes && plano.baseOk[horaAgora] && plano.baseP[horaAgora] > 0.2f) {
        fEsc = plano.consBase / plano.baseP[horaAgora];
        if (fEsc < 0.6f) fEsc = 0.6f;
        if (fEsc > 1.6f) fEsc = 1.6f;
    }
    pc.nH = planoHorizonte(horaAgora, idx);

    for (int i = 0; i < pc.nH; i++) {
        int   h    = (horaAgora + i) % 24;
        float gRaw = (idx + i < PREV_TOTAL_HORAS) ? previsao.ahPrevisto[idx + i] : 0.0f;
        pc.lfC[i] = lampFracHora(h, gRaw);
        pc.lfJ[i] = lampFracHoraJ(h, gRaw);

        float semLamp, ev = 0.0f;
        if (plano.usaPadroes) {
            if (i == 0 || !plano.baseOk[h]) semLamp = plano.consBase;
            else {
                float dec = 1.0f - (float)i / 12.0f; if (dec < 0.0f) dec = 0.0f;
                semLamp = plano.baseP[h] * (1.0f + (fEsc - 1.0f) * dec);
            }
            int ab = horaAgora + i;
            if (ab < 72) ev = plano.evAbs[ab];
        } else {
            if (i == 0 || !plano.perfilOk[h]) semLamp = plano.consBase;
            else {
                semLamp = plano.perfil[h] - pc.lfC[i] * aC - pc.lfJ[i] * aJ - aF;   // fonte = 24 h
                if (semLamp < 0.0f) semLamp = 0.0f;
            }
        }
        pc.base[i] = semLamp;
        pc.ev[i]   = ev;
        pc.ger[i]  = gRaw * PLANO_FATOR_GERACAO;
    }
}

static SimPlano planoSimular(bool comC, bool comJ, bool comF, int horaAgora, int minAgora,
                             float nivel0, float capUtil) {
    SimPlano r; memset(&r, 0, sizeof(r));
    r.nivelMin = 1e9f; r.idxFalta = -1; r.idxExc = -1;
    float aC = ilumCfg.claridade ? plano.lampA  : 0.0f;
    float aJ = ilumCfg.jardim    ? plano.jardA  : 0.0f;
    float aF = ilumCfg.fonte     ? plano.fonteA : 0.0f;
    float nivel = nivel0, f0 = (60 - minAgora) / 60.0f, somaC = 0, somaG = 0;

    for (int i = 0; i < pc.nH; i++) {
        float frac = (i == 0) ? f0 : 1.0f;
        float cons = pc.base[i] + pc.ev[i] + (comC ? pc.lfC[i] * aC : 0.0f)
                   + (comJ ? pc.lfJ[i] * aJ : 0.0f) + (comF ? aF : 0.0f);
        float ger  = pc.ger[i];
        float novo = nivel + (ger - cons) * frac;
        if (r.idxExc < 0 && ger > cons && novo > capUtil + 0.05f) r.idxExc = i;
        nivel = (novo > capUtil) ? capUtil : novo;
        somaC += cons * frac; somaG += ger * frac;
        if (nivel < r.nivelMin) { r.nivelMin = nivel; r.idxMin = i; r.cons = somaC; r.ger = somaG; }
        if (nivel < 0.0f && r.idxFalta < 0) r.idxFalta = i;
    }
    int a = horaAgora + r.idxMin + 1;
    r.fimH = a % 24; r.fimD = a / 24;
    if (r.idxFalta >= 0) { a = horaAgora + r.idxFalta + 1; r.faltaH = a % 24; r.faltaD = a / 24; }
    else { r.faltaH = -1; r.faltaD = 0; }
    if (r.idxExc >= 0) { a = horaAgora + r.idxExc; r.excH = a % 24; r.excD = a / 24; }
    else { r.excH = -1; r.excD = 0; }
    return r;
}

// 0 ok | 1 alguma carga externa desligada basta | 2 economizar
static int planoVerWeb(uint8_t nivel) { return nivel == 0 ? 0 : (nivel <= 3 ? 1 : 2); }

void atualizarPlanoEnergia() {
    static unsigned long tUlt = 0, tSem = 0;
    static bool sobraLogada = false;

    if (modoTeste || otaAtivo) { plano.sobraSolar = false; return; }
    unsigned long agora = millis();
    if (tUlt != 0 && agora - tUlt < PLANO_INTERVALO_MS) return;
    unsigned long dt = (tUlt == 0) ? PLANO_INTERVALO_MS : (agora - tUlt);
    tUlt = agora;

    bool sobra = sobraSolarAgora();

    // 1) consumo base da casa (sem cargas externas)
    if (bmsFresca()) {
        float base = sensores.correnteCasa - ilumConsumoLigado();
        if (base < 0.0f) base = 0.0f;
        if (!plano.consIniciado) { plano.consLenta = base; plano.consIniciado = true; }
        else if (!sobra || base < plano.consLenta)
            plano.consLenta += ((float)dt / (600000.0f + dt)) * (base - plano.consLenta);

        if (plano.usaPadroes && pad.iniciado) {
            float b = pad.base - ilumConsumoLigado();
            plano.consBase = (b < 0.0f) ? 0.0f : b;
        } else plano.consBase = plano.consLenta;
    }

    // 2) aprendizado dos padroes (a cada virada de hora)
    struct tm t;
    bool tempoOK = obterTempoAtual(t);
    if (tempoOK && t.tm_hour != plano.horaPerfil) { plano.horaPerfil = t.tm_hour; padroesRecalcular(); }
    if (tempoOK) padroesPrever(t.tm_hour, t.tm_min);

    // 3) protecao ativa: planejador nao interfere
    if (protecao.ativa) {
        plano.sobraSolar = false; plano.verConf = -2; plano.verPend = -1;
        plano.lampBloqueada = plano.jardBloqueada = plano.fonteBloqueada = false;
        plano.nivelConf = plano.nivelPend = 0; plano.reducaoA = plano.reducaoW = 0;
        return;
    }

    // 4) sobra solar real: pode ligar tudo
    plano.sobraSolar = sobra;
    if (sobra) {
        if (!sobraLogada) { sobraLogada = true; adicionarLog("Plano: sobra solar, sem restricao"); }
        plano.verConf = plano.verPend = 0; plano.tPend = agora;
        plano.lampBloqueada = plano.jardBloqueada = plano.fonteBloqueada = false;
        plano.nivelConf = plano.nivelPend = 0; plano.analisandoAte = 0;
        plano.reducaoA = plano.reducaoW = 0; plano.semMotivo = 0; tSem = 0;
        return;
    }
    sobraLogada = false;

    // 5) pre-requisitos
    bool  relogioOK = tempoOK && cfgTempo.ntpAtivo && ntpSincronizado;
    int   idx = getIndiceHoraAtual();
    float cap = dadosBanco.capacidadeTotal;
    int   sm  = 0;
    if (!cfgPrevisao.ativa || !cfgPrevisao.configurada || !previsao.valido) sm = 1;
    else if (!bmsFresca() || !cfgBMS.configurada)                           sm = 2;
    else if (!relogioOK || idx < 0)                                         sm = 3;
    else if (cap < 1.0f || !plano.consIniciado)                             sm = 4;
    else if (!plano.usaPadroes)                                             sm = 5;

    if (sm) {
        plano.semMotivo = sm;
        if (tSem == 0) tSem = agora;
        if (agora - tSem > 900000UL) {
            if (plano.verConf != -1) adicionarLog("Plano: sem dados, modo normal");
            plano.verConf = plano.verPend = -1;
            plano.lampBloqueada = plano.jardBloqueada = plano.fonteBloqueada = false;
            plano.nivelConf = plano.nivelPend = 0; plano.reducaoA = plano.reducaoW = 0;
        }
        return;
    }
    tSem = 0; plano.semMotivo = 0;

    // 6) simulacoes (cache do horizonte 1x)
    float nivel0  = cap * (dadosBMS.soc - protecao.reservaPct) / 100.0f; if (nivel0 < 0.0f) nivel0 = 0.0f;
    float capUtil = cap * (100.0f - protecao.reservaPct) / 100.0f;
    float margem  = cap * PLANO_MARGEM_PCT / 100.0f;
    float extra   = cap * PLANO_MARGEM_LIB_PCT / 100.0f;
    plano.margemAh = margem;

    planoPrepararCache(t.tm_hour, idx);
    SimPlano simAll = planoSimular(true,  true,  true,  t.tm_hour, t.tm_min, nivel0, capUtil);
    SimPlano simCF  = planoSimular(true,  false, true,  t.tm_hour, t.tm_min, nivel0, capUtil);  // sem jardim
    SimPlano simC   = planoSimular(true,  false, false, t.tm_hour, t.tm_min, nivel0, capUtil);  // so claridade
    SimPlano simN   = planoSimular(false, false, false, t.tm_hour, t.tm_min, nivel0, capUtil);  // nada
    plano.com = simAll;

    // histerese: para liberar o que estava bloqueado exige margem extra
    bool okAll = simAll.nivelMin >= margem + (plano.nivelConf >= 1 ? extra : 0.0f);
    bool okCF  = simCF.nivelMin  >= margem + (plano.nivelConf >= 2 ? extra : 0.0f);
    bool okC   = simC.nivelMin   >= margem + (plano.nivelConf >= 3 ? extra : 0.0f);
    bool okN   = simN.nivelMin   >= margem;
    uint8_t alvo = okAll ? 0 : (okCF ? 1 : (okC ? 2 : (okN ? 3 : 4)));

    // 7) confirmacao temporal
    uint8_t nivelAntes = plano.nivelConf;
    if (plano.verConf < 0) { plano.nivelConf = plano.nivelPend = alvo; plano.tPend = agora; }
    else {
        if (alvo != plano.nivelPend) { plano.nivelPend = alvo; plano.tPend = agora; }
        if (alvo != plano.nivelConf) {
            unsigned long espera = (alvo > plano.nivelConf) ? PLANO_CONFIRMA_BLOQ_MS : PLANO_CONFIRMA_LIB_MS;
            if (agora - plano.tPend >= espera) {
                plano.nivelConf = alvo;
                static const char* const M[5] = {
                    "Plano: energia OK, tudo liberado", "Plano: jardim OFF basta",
                    "Plano: jardim+fonte OFF basta",    "Plano: iluminacao externa OFF basta",
                    "Plano: ECONOMIZAR energia" };
                adicionarLog(M[alvo]);
            }
        }
    }
    plano.verConf = planoVerWeb(plano.nivelConf);
    plano.verPend = planoVerWeb(plano.nivelPend);
    plano.jardBloqueada  = (plano.nivelConf >= 1);
    plano.fonteBloqueada = (plano.nivelConf >= 2);
    plano.lampBloqueada  = (plano.nivelConf >= 3);
    if (plano.nivelConf > nivelAntes) plano.analisandoAte = agora + 600000UL;

    plano.sem = (plano.nivelConf == 1) ? simCF : (plano.nivelConf == 2) ? simC : simN;

    // 8) quanto reduzir (so no nivel 4)
    plano.reducaoA = 0; plano.reducaoW = 0;
    if (plano.nivelConf == 4) {
        float falta = margem - simN.nivelMin;
        if (falta > 0.0f) {
            int periodo = simN.idxMin + 1; if (periodo < 1) periodo = 1;
            float vB = (dadosBanco.tensaoTotal > 1.0f) ? dadosBanco.tensaoTotal : 12.0f;
            plano.reducaoA = falta / periodo;
            plano.reducaoW = plano.reducaoA * vB;
        }
    }
}

// ═══ BLOCO 22 — CONTROLE DAS CARGAS EXTERNAS: 0 Claridade | 1 Jardim | 2 Fonte (24 h) ═══
// Ordem de corte do planejador: jardim -> fonte -> claridade -> economizar.
// Limiar de SOC: claridade = L | fonte = L+5% | jardim = L+10%.
static const char* const ILUM_NOME[ILUM_N] = {"Claridade", "Jardim", "Fonte"};
bool ilumSocBloq[ILUM_N] = {false, false, false};

static inline bool ilumAtiva(int k)     { return k == 0 ? ilumCfg.claridade : k == 1 ? ilumCfg.jardim : ilumCfg.fonte; }
static inline bool ilumRelayOn(int k)   { return k == 0 ? estados.lampExt   : k == 1 ? estados.lampJardim : estados.fonte; }
static inline bool ilumPlanoBloq(int k) { return k == 0 ? plano.lampBloqueada : k == 1 ? plano.jardBloqueada : plano.fonteBloqueada; }
static void ilumRele(int k, bool on)    { releSetK(k + 1, on); }   // k=0..2 -> rele 1..3

bool ilumNoturno(int k, const struct tm& t) {
    if (k == 2) return true;                                   // fonte: 24 h
    if (k == 0) {                                              // claridade: horario configuravel
        int agora = t.tm_hour * 60 + t.tm_min;
        int liga  = LAMP_EXT_HORA_LIGA * 60 + LAMP_EXT_MIN_LIGA;
        int desl  = ilumCfg.clarDesligaMin;
        if (desl > liga) return (agora >= liga && agora < desl);
        return (agora >= liga || agora < desl);
    }
    int lig = LAMP_JARD_HORA_LIGA, des = ilumCfg.jardDesligaH;
    if (des > lig) return (t.tm_hour >= lig && t.tm_hour < des);
    return (t.tm_hour >= lig || t.tm_hour < des);
}

const char* ilumMotivoOff(int k) {
    if (!ilumAtiva(k))        return "desativada";
    if (calibAtiva())         return "calibrando sensor";
    if (protecao.ativa)       return "protecao da bateria";
    if (ilumCalAtiva())       return "medindo consumo";
    if (ilumPlanoBloq(k))     return "economia (planejador)";
    if (ilumSocBloq[k])       return "SOC baixo";
    if (!estados.invBaixa)    return "inversor desligado";
    if (k == 2)               return "aguardando";
    if (sensores.correntePainel > 0.5f) return "painel gerando (dia)";
    struct tm t;
    if (!obterTempoAtual(t))  return "sem relogio";
    if (!ilumNoturno(k, t))   return "fora do horario";
    return "aguardando";
}

void controlarLampExt() {
    if (modoTeste) return;

    // calibracao do sensor: todas as cargas desligadas
    if (calibAtiva()) {
        if (estados.lampExt)    desligarLampExt();
        if (estados.lampJardim) desligarLampJardim();
        if (estados.fonte)      desligarFonte();
        return;
    }
    // desativadas pelo usuario
    for (int k = 0; k < ILUM_N; k++)
        if (!ilumAtiva(k) && ilumRelayOn(k)) {
            ilumRele(k, false);
            snprintf(tempBuf, sizeof(tempBuf), "%s OFF: desativada", ILUM_NOME[k]);
            adicionarLog(tempBuf);
        }
    if (protecao.ativa) { garantirRelesOffProtecao(); return; }
    if (ilumCalAtiva()) return;

    // planejador
    for (int k = 0; k < ILUM_N; k++)
        if (ilumPlanoBloq(k) && ilumRelayOn(k)) {
            ilumRele(k, false);
            snprintf(tempBuf, sizeof(tempBuf), "%s OFF: economia (plano)", ILUM_NOME[k]);
            adicionarLog(tempBuf);
        }

    unsigned long agora = millis();
    if (agora - ultimoLampCheck < LAMP_EXT_CHECK_MS) return;
    ultimoLampCheck = agora;

    // histerese de SOC
    if (bmsFresca()) {
        float soc = dadosBMS.soc;
        float L = limiares.pctLampExt;
        float lim[ILUM_N] = { L, fminf(99.0f, L + LAMP_JARD_SOC_EXTRA_PCT), fminf(99.0f, L + LAMP_FONTE_SOC_EXTRA_PCT) };
        for (int k = 0; k < ILUM_N; k++) {
            if (!ilumSocBloq[k] && soc <= lim[k]) ilumSocBloq[k] = true;
            else if (ilumSocBloq[k] && soc >= lim[k] + LAMP_HISTERESE_PCT) ilumSocBloq[k] = false;
        }
    } else {
        for (int k = 0; k < ILUM_N; k++) ilumSocBloq[k] = false;
    }

    bool gerando = (sensores.correntePainel > 0.5f);
    struct tm t;
    bool tempoOK = obterTempoAtual(t);

    // desligamentos
    for (int k = 0; k < ILUM_N; k++) {
        if (!ilumAtiva(k) || !ilumRelayOn(k)) continue;
        const char* why = nullptr;
        if (k < 2 && gerando)                            why = "solar";
        else if (ilumSocBloq[k])                         why = "SOC baixo";
        else if (k < 2 && tempoOK && !ilumNoturno(k, t)) why = "fim do horario";
        if (why) {
            ilumRele(k, false);
            snprintf(tempBuf, sizeof(tempBuf), "%s OFF: %s", ILUM_NOME[k], why);
            adicionarLog(tempBuf);
        }
    }

    // ligamentos: so com o inversor ligado
    if (!estados.invBaixa) return;
    bool noite = !gerando && tempoOK;
    bool perm[ILUM_N];
    perm[0] = noite && ilumCfg.claridade && !plano.lampBloqueada && !ilumSocBloq[0] && ilumNoturno(0, t);
    perm[1] = noite && ilumCfg.jardim    && !plano.jardBloqueada && !ilumSocBloq[1] && ilumNoturno(1, t);
    perm[2] = ilumCfg.fonte && !plano.fonteBloqueada && !ilumSocBloq[2];

    // medicao de consumo (lampada so com rele desligado; fonte pode estar ligada)
    uint8_t want = 0;
    for (int k = 0; k < ILUM_N; k++)
        if (perm[k] && ilumPend(k) && (k == 2 || !ilumRelayOn(k) || ilum.forcar[k])) want |= (1 << k);
    if (want && ilumIniciarCal(want)) return;

    // uma carga por ciclo: evita degraus sobrepostos
    for (int k = 0; k < ILUM_N; k++) {
        if (perm[k] && !ilumRelayOn(k)) {
            ilumRele(k, true);
            if (tempoOK) snprintf(tempBuf, sizeof(tempBuf), "%s ON: %02d:%02d", ILUM_NOME[k], t.tm_hour, t.tm_min);
            else         snprintf(tempBuf, sizeof(tempBuf), "%s ON", ILUM_NOME[k]);
            adicionarLog(tempBuf);
            return;
        }
    }
}

// ═══ BLOCO 22B — CONSUMO DAS CARGAS EXTERNAS: MEDIÇÃO, PADRÃO, HISTÓRICO (30 DIAS) ═══
// Medicao ativa (so corrente, em A): 1) espera corrente da casa ESTAVEL (4 leituras, <= 0,25 A)
// 2) alterna a carga, espera 2,5 s, mede 6 s 3) restaura. Recalibra a cada 7 dias, ao ativar
// uma carga nova, por pedido manual, ou quando a medida passiva diverge >25% duas vezes.
void salvarConfigIlum() {
    prefs.begin("rrfs_ilum", false);
    prefs.putUChar("ver", 1);
    prefs.putBool ("c", ilumCfg.claridade);
    prefs.putBool ("j", ilumCfg.jardim);
    prefs.putBool ("f", ilumCfg.fonte);
    prefs.putUChar("jh", ilumCfg.jardDesligaH);
    prefs.putUShort("cm", ilumCfg.clarDesligaMin);
    prefs.end();
}

void salvarMedidasIlum() {
    prefs.begin("rrfs_ilum", false);
    for (int k = 0; k < ILUM_N; k++) {
        char kk[4];
        snprintf(kk, sizeof(kk), "a%d", k); prefs.putFloat(kk, ilum.A[k]);
        snprintf(kk, sizeof(kk), "n%d", k); prefs.putUChar(kk, ilum.nMed[k]);
        snprintf(kk, sizeof(kk), "d%d", k); prefs.putInt  (kk, (int)ilum.calDia[k]);
    }
    prefs.end();
}

void carregarConfigIlum() {
    float migra = plano.lampA;
    memset(&ilum, 0, sizeof(ilum));
    prefs.begin("rrfs_ilum", true);
    bool tem = (prefs.getUChar("ver", 0) == 1);
    ilumCfg.claridade    = tem ? prefs.getBool("c", true)  : true;
    ilumCfg.jardim       = tem ? prefs.getBool("j", false) : false;
    ilumCfg.fonte        = tem ? prefs.getBool("f", false) : false;
    ilumCfg.jardDesligaH = tem ? prefs.getUChar("jh", LAMP_JARD_HORA_DESLIGA) : LAMP_JARD_HORA_DESLIGA;
    const uint16_t clarPadrao = LAMP_EXT_HORA_DESLIGA * 60 + LAMP_EXT_MIN_DESLIGA;
    ilumCfg.clarDesligaMin = tem ? prefs.getUShort("cm", clarPadrao) : clarPadrao;
    for (int k = 0; k < ILUM_N; k++) {
        char kk[4];
        snprintf(kk, sizeof(kk), "a%d", k); ilum.A[k]      = prefs.getFloat(kk, k == 0 ? migra : 0.0f);
        snprintf(kk, sizeof(kk), "n%d", k); ilum.nMed[k]   = prefs.getUChar(kk, 0);
        snprintf(kk, sizeof(kk), "d%d", k); ilum.calDia[k] = prefs.getInt(kk, 0);
    }
    prefs.end();
    if (ilumCfg.jardDesligaH > 23) ilumCfg.jardDesligaH = LAMP_JARD_HORA_DESLIGA;
    if (ilumCfg.clarDesligaMin >= 1440) ilumCfg.clarDesligaMin = LAMP_EXT_HORA_DESLIGA * 60 + LAMP_EXT_MIN_DESLIGA;
    for (int k = 0; k < ILUM_N; k++)
        if (!(ilum.A[k] >= 0.0f && ilum.A[k] <= 40.0f)) ilum.A[k] = 0.0f;
        plano.lampA = ilum.A[0]; plano.jardA = ilum.A[1]; plano.fonteA = ilum.A[2];
    snprintf(tempBuf, sizeof(tempBuf), "Ilum: clar %.2fA | jard %.2fA | fonte %.2fA", ilum.A[0], ilum.A[1], ilum.A[2]);
    adicionarLog(tempBuf);
}

void ilumHistCarregar() {
    memset(ilumHist, 0, sizeof(ilumHist));
    if (!padFsOk || !LittleFS.exists(ILUM_ARQ)) return;
    File f = LittleFS.open(ILUM_ARQ, "r");
    if (!f) return;
    PadHdr h; memset(&h, 0, sizeof(h));
    bool ok = (f.size() == sizeof(PadHdr) + sizeof(ilumHist)) &&
              f.read((uint8_t*)&h, sizeof(h)) == sizeof(h) &&
              h.magic == ILUM_MAGIC && h.tam == sizeof(IlumDia);
    if (ok) ok = (f.read((uint8_t*)ilumHist, sizeof(ilumHist)) == sizeof(ilumHist));
    f.close();
    if (ok && padCrc((const uint8_t*)ilumHist, sizeof(ilumHist)) != h.crc) ok = false;
    if (!ok) { memset(ilumHist, 0, sizeof(ilumHist)); adicionarLog("Ilum: historico invalido, inicio limpo"); return; }
    int n = 0; for (int i = 0; i < HIST_DIAS; i++) if (ilumHist[i].ano) n++;
    snprintf(tempBuf, sizeof(tempBuf), "Ilum: %d dia(s) de historico", n);
    adicionarLog(tempBuf);
}

void ilumHistSalvarSeSujo(bool forcar) {
    static unsigned long tU = 0;
    if (!padFsOk || !ilumSujo) return;
    unsigned long agora = millis();
    if (!forcar && tU != 0 && agora - tU < 300000UL) return;
    tU = agora ? agora : 1;
    File f = LittleFS.open(ILUM_ARQ_TMP, "w");
    if (!f) return;
    PadHdr h;
    h.magic = ILUM_MAGIC; h.ver = 1; h.tam = sizeof(IlumDia);
    h.crc = padCrc((const uint8_t*)ilumHist, sizeof(ilumHist));
    size_t w = f.write((const uint8_t*)&h, sizeof(h));
    w += f.write((const uint8_t*)ilumHist, sizeof(ilumHist));
    f.close();
    if (w != sizeof(h) + sizeof(ilumHist)) { LittleFS.remove(ILUM_ARQ_TMP); return; }
    LittleFS.remove(ILUM_ARQ);
    if (LittleFS.rename(ILUM_ARQ_TMP, ILUM_ARQ)) ilumSujo = false;
}

void ilumHistApagar() {
    memset(ilumHist, 0, sizeof(ilumHist));
    ilumSujo = false;
    if (padFsOk) { LittleFS.remove(ILUM_ARQ); LittleFS.remove(ILUM_ARQ_TMP); }
}

static IlumDia* ilumDiaHoje() {
    struct tm t;
    if (!(cfgTempo.ntpAtivo && ntpSincronizado) || !obterTempoAtual(t)) return nullptr;
    if (!histDiaAtual.valido || histDiaAtual.dia != t.tm_mday ||
        histDiaAtual.mes != t.tm_mon + 1 || histDiaAtual.ano != t.tm_year + 1900) return nullptr;
    IlumDia& d = ilumHist[histIndiceAtual % HIST_DIAS];
    if (d.ano != histDiaAtual.ano || d.mes != histDiaAtual.mes || d.dia != histDiaAtual.dia) {
        memset(&d, 0, sizeof(d));
        d.ano = histDiaAtual.ano; d.mes = histDiaAtual.mes; d.dia = histDiaAtual.dia;
        ilumSujo = true;
    }
    return &d;
}

static void ilumContabilizar(unsigned long agora) {
    static unsigned long tU = 0;
    static float accS[ILUM_N] = {0}, accAh[ILUM_N] = {0};
    float dt = (tU == 0) ? 0.0f : (float)(agora - tU) / 1000.0f;
    tU = agora;
    if (dt > 5.0f) dt = 5.0f;
    bool on[ILUM_N] = { estados.lampExt && ilumCfg.claridade, estados.lampJardim && ilumCfg.jardim,
                        estados.fonte && ilumCfg.fonte };
    for (int k = 0; k < ILUM_N; k++) {
        if (on[k]) { accS[k] += dt; accAh[k] += ilum.A[k] * dt / 3600.0f; }
        if (accS[k] >= 60.0f) {
            IlumDia* d = ilumDiaHoje();
            if (d) {
                uint16_t m = (uint16_t)(accS[k] / 60.0f);
                d->minOn[k] += m; accS[k] -= m * 60.0f;
                uint16_t a = (uint16_t)(accAh[k] * 100.0f);
                d->ahX100[k] += a; accAh[k] -= a / 100.0f;
                ilumSujo = true;
            } else if (accS[k] > 3600.0f) { accS[k] = 0; accAh[k] = 0; }
        }
    }
}

static long ilumHojeDias() {
    struct tm t;
    if (!(cfgTempo.ntpAtivo && ntpSincronizado) || !obterTempoAtual(t)) return 0;
    return saudeDias(t.tm_year + 1900, t.tm_mon + 1, t.tm_mday);
}

float ilumConsumoLigado() {
    float s = 0.0f;
    if (ilumCfg.claridade && estados.lampExt)    s += ilum.A[0];
    if (ilumCfg.jardim    && estados.lampJardim) s += ilum.A[1];
    if (ilumCfg.fonte     && estados.fonte)      s += ilum.A[2];
    return s;
}

bool ilumCalAtiva() { return ilum.estado != 0; }

bool ilumPend(int k) {
    if (!ilumAtiva(k)) return false;
    if (ilum.forcar[k] || ilum.A[k] <= 0.05f) return true;
    long hoje = ilumHojeDias();
    if (hoje == 0) return false;                         // sem relogio confiavel: nao agenda semanal
    if (ilum.calDia[k] == 0) return true;
    return (hoje - ilum.calDia[k]) >= ILUM_CAL_DIAS;
}

// novo quadro de corrente do BMS -> corrente da casa (A) instantanea
static bool ilumNovoFrame(float& casa) {
    static unsigned long tUlt = 0;
    if (!bmsFresca() || dadosBMS.tUltimaDado == tUlt) return false;
    tUlt = dadosBMS.tUltimaDado;
    casa = sensores.correntePainel - dadosBanco.correnteTotal;   // bateria + = carga
    if (casa < 0.0f) casa = 0.0f;
    return true;
}

static void ilumPushFrame(float v) {
    for (int i = 0; i < 3; i++) ilum.fr[i] = ilum.fr[i + 1];
    ilum.fr[3] = v;
    if (ilum.nFr < 4) ilum.nFr++;
}

static bool ilumEstavel(float& media) {
    if (ilum.nFr < 4) return false;
    float mn = ilum.fr[0], mx = ilum.fr[0], s = 0;
    for (int i = 0; i < 4; i++) {
        if (ilum.fr[i] < mn) mn = ilum.fr[i];
        if (ilum.fr[i] > mx) mx = ilum.fr[i];
        s += ilum.fr[i];
    }
    media = s / 4.0f;
    return (mx - mn) <= ILUM_ESTAVEL_A;
}

bool ilumIniciarCal(uint8_t want) {
    unsigned long agora = millis();
    if (ilum.estado != 0) return true;
    if (!sistemaEstabilizado || !bmsFresca() || modoTeste || otaAtivo || calibAtiva()) return false;
    if (ilum.tProx != 0 && (long)(ilum.tProx - agora) > 0) return false;
    uint8_t m = 0;
    for (int k = 0; k < ILUM_N; k++)
        if ((want & (1 << k)) && (long)(agora - ilum.tRetry[k]) >= 0) m |= (1 << k);
    if (!m) return false;
    ilum.mask = m; ilum.estado = 1; ilum.k = -1; ilum.aplicado = false;
    ilum.tEst = agora; ilum.tFase = agora; ilum.nFr = 0;
    adicionarLog("Ilum: medindo consumo (aguardando corrente estavel)");
    return true;
}

static void ilumFinalizar(const char* motivo, bool adiar) {
    if (ilum.aplicado && ilum.k >= 0) ilumRele(ilum.k, ilum.origOn);   // restaura o estado original
    ilum.aplicado = false; ilum.estado = 0; ilum.mask = 0; ilum.k = -1;
    ultimoLampCheck = 0;
    if (adiar) { ilum.tProx = millis() + ILUM_ADIA_MS; if (!ilum.tProx) ilum.tProx = 1; }
    adicionarLog(motivo);
}

static void ilumRegistrar(int k, float delta) {
    unsigned long agora = millis();
    if (delta < ILUM_MIN_DELTA_A || delta > 40.0f) {
        snprintf(tempBuf, sizeof(tempBuf), "Ilum %s: variacao %.2fA invalida", ILUM_NOME[k], delta);
        adicionarLog(tempBuf);
        ilum.tRetry[k] = agora + ILUM_RETRY_INVALIDO_MS; if (!ilum.tRetry[k]) ilum.tRetry[k] = 1;
        ilum.forcar[k] = false;
        return;
    }
    float antigo = ilum.A[k];
    if (antigo > 0.05f && fabsf(delta - antigo) / antigo <= 0.20f) ilum.A[k] = 0.5f * (antigo + delta);
    else ilum.A[k] = delta;
    if (ilum.nMed[k] < 250) ilum.nMed[k]++;
    ilum.calDia[k] = (int32_t)ilumHojeDias();
    ilum.strikes[k] = 0; ilum.forcar[k] = false; ilum.tRetry[k] = 0;
    salvarMedidasIlum();
    IlumDia* d = ilumDiaHoje();
    if (d) { float m = ilum.A[k] * 10.0f + 0.5f; d->medA10[k] = (uint8_t)(m > 255.0f ? 255.0f : m); ilumSujo = true; }
    float vB = (dadosBanco.tensaoTotal > 1.0f) ? dadosBanco.tensaoTotal : 12.0f;
    snprintf(tempBuf, sizeof(tempBuf), "Ilum %s: %.2fA (~%.0fW) medido", ILUM_NOME[k], ilum.A[k], ilum.A[k] * vB);
    adicionarLog(tempBuf);
}

// medida passiva (degrau visto pelo detector de padroes): confere o padrao salvo
void ilumVerificaPassivo(int k, float delta) {
    if (k < 0 || k >= ILUM_N || delta < ILUM_MIN_DELTA_A || !ilumAtiva(k)) return;
    if (ilum.A[k] <= 0.05f) {
        ilum.A[k] = delta; salvarMedidasIlum();
        snprintf(tempBuf, sizeof(tempBuf), "Ilum %s: ~%.2fA (provisorio)", ILUM_NOME[k], delta);
        adicionarLog(tempBuf);
        return;
    }
    float err = fabsf(delta - ilum.A[k]) / ilum.A[k];
    if (err <= 0.25f) { ilum.A[k] = 0.9f * ilum.A[k] + 0.1f * delta; ilum.strikes[k] = 0; salvarMedidasIlum(); }
    else if (++ilum.strikes[k] >= 2) {
        ilum.strikes[k] = 0; ilum.forcar[k] = true; ilum.tRetry[k] = 0;
        snprintf(tempBuf, sizeof(tempBuf), "Ilum %s: consumo mudou (%.2f->%.2fA)", ILUM_NOME[k], ilum.A[k], delta);
        adicionarLog(tempBuf);
    }
}

void atualizarIluminacao() {
    unsigned long agora = millis();
    ilumContabilizar(agora);
    plano.lampA = ilum.A[0]; plano.jardA = ilum.A[1]; plano.fonteA = ilum.A[2];
    ilumHistSalvarSeSujo(false);
    if (ilum.estado == 0) return;

    bool soFonte = ((ilum.mask & 3) == 0);           // fonte pode ser medida com painel gerando
    if (modoTeste || otaAtivo || protecao.ativa || calibAtiva() || !bmsFresca() || !estados.invBaixa ||
        (sensores.correntePainel > 0.5f && !soFonte)) {
        ilumFinalizar("Ilum: medicao cancelada (condicoes mudaram)", true);
        return;
    }

    float v = 0;
    bool novo = ilumNovoFrame(v);
    if (novo && ilum.estado == 1) ilumPushFrame(v);

    switch (ilum.estado) {
        case 1: {                                   // espera corrente estavel
            float m;
            if (ilumEstavel(m)) { ilum.base = m; ilum.estado = 2; }
            else if (agora - ilum.tEst > ILUM_ESTAB_TIMEOUT_MS)
                ilumFinalizar("Ilum: corrente instavel, medicao adiada", true);
            break;
        }
        case 2: {                                   // aplica: liga (ou desliga, se ja estava ligada)
            int k = 0; while (k < ILUM_N - 1 && !(ilum.mask & (1 << k))) k++;
            ilum.k = k;
            ilum.origOn = ilumRelayOn(k);
            ilumRele(k, !ilum.origOn);
            ilum.aplicado = true; ilum.tFase = agora; ilum.estado = 3;
            break;
        }
        case 3:                                     // deixa a corrente assentar
            if (agora - ilum.tFase >= ILUM_ASSENTA_MS) { ilum.estado = 4; ilum.tFase = agora; ilum.nAm = 0; ilum.soma = 0; }
            break;
        case 4: {                                   // mede por ~6 s
            if (novo) { ilum.soma += v; ilum.nAm++; }
            unsigned long dt = agora - ilum.tFase;
            if ((dt >= ILUM_MEDE_MS && ilum.nAm >= 2) || dt >= ILUM_MEDE_MS + 6000UL) {
                int k = ilum.k;
                if (ilum.nAm >= 2) {
                    float depois = ilum.soma / ilum.nAm;
                    ilumRegistrar(k, ilum.origOn ? (ilum.base - depois) : (depois - ilum.base));
                } else ilumRegistrar(k, 0.0f);
                ilumRele(k, ilum.origOn);           // restaura
                ilum.aplicado = false;
                ilum.mask &= ~(1 << k);
                ilum.estado = 6; ilum.tFase = agora;
            }
            break;
        }
        case 6:                                     // espera o retorno e segue p/ a proxima
            if (agora - ilum.tFase >= ILUM_RETORNO_MS) {
                if (!ilum.mask) ilumFinalizar("Ilum: medicao concluida", false);
                else { ilum.estado = 1; ilum.nFr = 0; ilum.tEst = agora; }
            }
            break;
    }
}

// ═══ BLOCO 22C — CALIBRACAO AUTOMATICA DO SENSOR DO PAINEL (qualquer corrente) ═══
//  1) desliga inversor + cargas externas e confere o sinal AC (detecta rele invertido)
//  2) espera a corrente da bateria ficar ESTAVEL (qualquer valor)
//       - bateria carregando: painel = I_bateria + consumo proprio
//       - sem carga (noite / bateria cheia): painel = 0 A
//  3) aplica o offset e confirma por 30 s direto pela tensao do sensor (sem zona morta)
//  4) salva e religa tudo
//  A noite o sistema tambem mede o consumo proprio (controlador/ESP32) e usa de dia.
#define CAL_TOTAL_MAX_MS     900000UL   // 15 min no total
#define CALQ_ESPERA_MAX_MS   600000UL   // 10 min esperando condicao valida
#define CALQ_ASSENTA_MS       12000UL   // enche o filtro do painel (12 s) e do BMS
#define CALQ_HORA_NOITE_INI       21    // noite garantida: 21h ate 5h
#define CALQ_HORA_NOITE_FIM        5
#define CALQ_IB_CARGA_A         0.15f   // acima disso a bateria esta carregando
#define CALQ_DESC_DIA_MAX_A     1.0f    // de dia, descarga maior que isso nao permite zerar
#define CALQ_IDLE_MAX_A         2.0f    // maior consumo proprio aceito
#define CALQ_OFF_DESVIO_MV    450       // offset do zero deve ficar em 2500 +- 450 mV
#define CALQ_TOL_A              0.25f
#define CALQ_TOL_REL            0.05f

static bool  calModoZero = false;
static float calIdleA    = 0.0f;        // consumo proprio salvo (A)
static float calIdleNovo = -1.0f;       // medido nesta calibracao (-1 = nao medido)
static float calIbMin = 0.0f, calIbMax = 0.0f;

bool calibAtiva() { return cal.fase >= 1 && cal.fase <= 3; }

static void calMsg(const char* m) { strncpy(cal.msg, m, sizeof(cal.msg) - 1); cal.msg[sizeof(cal.msg) - 1] = '\0'; }
static void calReleInv(bool on) { releSet(PIN_RELE_INV_ALTA, cfgInv.invertReleInvBaixa, on); estados.invBaixa = on; }

static void calZerarJanela() {
    cal.n = 0; cal.somaIp = cal.somaIb = cal.somaMv = 0;
    calIbMin = 1e9f; calIbMax = -1e9f;
}

static void calAmostrar() {
    float ib = sensores.correnteBateria;
    if (ib < calIbMin) calIbMin = ib;
    if (ib > calIbMax) calIbMax = ib;
    cal.somaIb += ib; cal.somaMv += painelMvMedia; cal.n++;
}

static bool calNoite() {
    struct tm t;
    if (!obterTempoAtual(t)) return false;          // sem relogio: usa as regras de dia
    return (t.tm_hour >= CALQ_HORA_NOITE_INI || t.tm_hour < CALQ_HORA_NOITE_FIM);
}

static float calSens() { return (calibPainel.sensMvA > 1.0f) ? calibPainel.sensMvA : PAINEL_SENS_MV_A; }

// Resultado da ultima calibracao (persistente: visto na pagina Sensores quando o WiFi volta)
void calResultadoCarregar(CalResultado& r) {
    memset(&r, 0, sizeof(r));
    prefs.begin("rrfs_cal", true);
    r.existe = prefs.isKey("r_ok");
    if (r.existe) {
        r.ok    = prefs.getBool ("r_ok", false);
        r.err   = prefs.getFloat("r_err", 0.0f);
        r.ruido = prefs.getFloat("r_rui", 0.0f);
        r.off   = prefs.getInt  ("r_off", 0);
        r.ts    = prefs.getUInt ("r_ts", 0);
        String m = prefs.getString("r_msg", "");
        strncpy(r.msg, m.c_str(), sizeof(r.msg) - 1);
    }
    prefs.end();
}

static void calResultadoSalvar(bool ok) {
    prefs.begin("rrfs_cal", false);
    prefs.putBool  ("r_ok",  ok);
    prefs.putFloat ("r_err", cal.erro);
    prefs.putFloat ("r_rui", painelRuidoA);
    prefs.putInt   ("r_off", calibPainel.offsetMV);
    prefs.putUInt  ("r_ts",  relogioValido() ? (uint32_t)time(nullptr) : 0);
    prefs.putString("r_msg", cal.msg);
    prefs.end();
}

static void calFalha(const char* m) {
    carregarCalibSensores();                      // restaura o offset salvo
    cal.fase = 5; calMsg(m); ultimoLampCheck = 0;
    calResultadoSalvar(false);
    adicionarLog("Calib: FALHOU, religando inversor e cargas");
}

static void calConcluir() {
    prefs.begin("rrfs_cal", false);
    prefs.putInt("pn_off", calibPainel.offsetMV);
    if (calIdleNovo >= 0.0f) prefs.putFloat("pn_idle", calIdleNovo);
    prefs.end();
    cal.fase = 4; ultimoLampCheck = 0;
    calMsg(calModoZero ? "Zero calibrado (painel em 0 A)" : "Calibrado com corrente e confirmado");
    calResultadoSalvar(true);
    snprintf(tempBuf, sizeof(tempBuf), "Calib OK: offset=%d erro=%.2fA %s",
             calibPainel.offsetMV, cal.erro, calModoZero ? "(zero)" : "(carga)");
    adicionarLog(tempBuf);
}

void calibIniciar() {
    if (calibAtiva()) return;
    modoTeste = false; reTesteK = -1;
    bool jaCorrigido = cal.releInvertido;
    memset(&cal, 0, sizeof(cal));
    cal.releInvertido = jaCorrigido;

    // unica pre-condicao: BMS com dados (qualquer hora, qualquer corrente)
    if (!bmsFresca()) { cal.fase = 5; calMsg("BMS sem dados: conecte a BMS antes de calibrar"); return; }

    prefs.begin("rrfs_cal", true);
    calIdleA = prefs.getFloat("pn_idle", 0.0f);
    prefs.end();
    if (!(calIdleA >= 0.0f && calIdleA <= CALQ_IDLE_MAX_A)) calIdleA = 0.0f;
    calIdleNovo = -1.0f;
    calModoZero = false;

    cal.fase = 1; cal.tIni = cal.tFase = millis();
    cal.invOriginal = cfgInv.invertReleInvBaixa;
    calReleInv(false);
    desligarLampExt(); desligarLampJardim(); desligarFonte();
    maqBaixa.estado = INV_A_DESLIGADO; maqBaixa.tInicioEstado = millis();
    calMsg("Desligando inversor e cargas; conferindo o sinal AC");
    adicionarLog("Calib: iniciada (inversor e cargas OFF)");
}

void calibCancelar() {
    if (!calibAtiva()) return;
    if (cal.flipPendente) { cfgInv.invertReleInvBaixa = cal.invOriginal; cal.flipPendente = false; }
    carregarCalibSensores();
    cal.fase = 0; calMsg("Calibracao cancelada");
    ultimoLampCheck = 0;
    adicionarLog("Calib: cancelada");
}

void atualizarCalibracao() {
    if (!calibAtiva()) return;
    unsigned long agora = millis();
    if (modoTeste || otaAtivo) { calibCancelar(); return; }
    if (agora - cal.tIni > CAL_TOTAL_MAX_MS) {
        if (cal.flipPendente) { cfgInv.invertReleInvBaixa = cal.invOriginal; cal.flipPendente = false; }
        calFalha("Tempo maximo excedido (15 min)");
        return;
    }
    if (estados.lampExt)    desligarLampExt();
    if (estados.lampJardim) desligarLampJardim();
    if (estados.fonte)      desligarFonte();

    switch (cal.fase) {
        case 1: {   // inversor OFF + conferencia pelo sinal AC (detecta rele invertido)
            unsigned long dt = agora - cal.tFase;
            if (!acBaixaPresente() && dt >= CAL_AC_QUEDA_MS) {
                if (cal.flipPendente) {
                    cal.flipPendente = false; cal.releInvertido = true; releInvAutoCorrigido = true;
                    salvarConfigInversores();
                    adicionarLog("Calib: rele do inversor estava INVERTIDO, corrigido");
                }
                cal.fase = 2; cal.tFase = agora; calZerarJanela();
                calMsg("Aguardando a corrente estabilizar");
            } else if (acBaixaPresente() && dt >= CAL_AC_TIMEOUT_MS) {
                if (!cal.flipPendente) {            // AC presente com rele "OFF": testa rele invertido
                    cal.flipPendente = true;
                    cfgInv.invertReleInvBaixa = !cfgInv.invertReleInvBaixa;
                    calReleInv(false);
                    cal.tFase = agora;
                    calMsg("AC ainda presente: testando rele invertido");
                } else {                            // continua presente mesmo invertendo
                    cfgInv.invertReleInvBaixa = cal.invOriginal; cal.flipPendente = false;
                    calReleInv(false);
                    calFalha("Sinal AC continua presente. Verifique o rele/sensor AC");
                }
            }
            break;
        }
        case 2: {   // espera corrente estavel (qualquer valor)
            if (agora - cal.tIni > CALQ_ESPERA_MAX_MS) {
                calFalha("Sem condicao estavel em 10 min. Tente de novo");
                break;
            }
            if (!bmsFresca()) {
                cal.tFase = agora; calZerarJanela();
                calMsg("Aguardando dados da BMS");
                break;
            }
            unsigned long dt = agora - cal.tFase;
            if (dt < CALQ_ASSENTA_MS / 2) break;    // descarta o transitorio do desligamento
            calAmostrar();
            if (dt < CALQ_ASSENTA_MS || cal.n < 8) break;

            float ib = cal.somaIb / cal.n, mv = cal.somaMv / cal.n;
            if (calIbMax - calIbMin > fmaxf(0.40f, 0.08f * fabsf(ib))) {
                cal.tFase = agora; calZerarJanela();
                calMsg("Corrente oscilando, aguardando estabilizar");
                break;
            }

            bool noite = calNoite();
            bool zero  = (ib < CALQ_IB_CARGA_A);
            if (zero && !noite && ib < -(calIdleA + CALQ_DESC_DIA_MAX_A)) {
                cal.tFase = agora; calZerarJanela();
                calMsg("Bateria descarregando de dia: desligue cargas ou calibre a noite");
                break;
            }

            float ref = zero ? 0.0f : ib + calIdleA;
            int   off = (int)(mv + ref * calSens() + 0.5f);
            if (zero && abs(off - PAINEL_OFFSET_MV) > CALQ_OFF_DESVIO_MV) {
                cal.tFase = agora; calZerarJanela();
                snprintf(cal.msg, sizeof(cal.msg), "Zero fora da faixa (%d mV): painel gerando ou sensor ruim", off);
                break;
            }

            // a noite o painel e 0 A com certeza: a descarga vista e o consumo proprio
            if (zero && noite && -ib <= CALQ_IDLE_MAX_A) calIdleNovo = (ib < 0.0f) ? -ib : 0.0f;

            calModoZero = zero;
            calibPainel.offsetMV = off;
            cal.fase = 3; cal.tFase = agora; calZerarJanela();
            calMsg(zero ? "Zerando o sensor, confirmando por 30 s"
            : "Offset aplicado, confirmando por 30 s");
            break;
        }
        case 3: {   // confirma por CAL_VERIFICA_MS
            bool mudou = !bmsFresca() ||
            (calModoZero ? sensores.correnteBateria >  CALQ_IB_CARGA_A + 0.15f
            : sensores.correnteBateria <  CALQ_IB_CARGA_A * 0.3f);
            if (mudou) {
                carregarCalibSensores();
                cal.fase = 2; cal.tFase = agora; calZerarJanela();
                calMsg("A corrente mudou: reiniciando a medida");
                break;
            }
            unsigned long dt = agora - cal.tFase;
            if (dt >= CAL_SETTLE_MS) calAmostrar();
            if (dt >= CAL_SETTLE_MS + CAL_VERIFICA_MS && cal.n >= 20) {
                float ib  = cal.somaIb / cal.n, mv = cal.somaMv / cal.n;
                float ref = calModoZero ? 0.0f : fmaxf(0.0f, ib + calIdleA);
                // calculo direto pela tensao: sem a zona morta e sem cortar negativos
                float ip  = ((float)calibPainel.offsetMV - mv) / calSens();
                cal.erro  = ip - ref;
                float tol = fmaxf(fmaxf(CALQ_TOL_A, CALQ_TOL_REL * ref), 0.5f * painelRuidoA);
                if (fabsf(cal.erro) <= tol) {
                    calConcluir();
                } else if (++cal.tentativa >= CAL_MAX_TENTATIVAS) {
                    calFalha("Nao confirmou em 3 tentativas (corrente instavel ou sensor ruim)");
                } else {                            // reajusta com as medias da janela
                    calibPainel.offsetMV = (int)(mv + ref * calSens() + 0.5f);
                    cal.tFase = agora; calZerarJanela();
                    calMsg("Reajustando e confirmando de novo");
                }
            }
            break;
        }
    }
}

// ═══ BLOCO 23 — CONTROLE GERAL DE ENERGIA ═══
void controlarEnergia() {
    if (modoTeste) return;
    atualizarProtecao();
    atualizarSaudeBateria();     // capacidade + resistencia
    atualizarPadroes();          // detector de padroes (base + eventos)
    atualizarIluminacao();       // medicao de consumo + historico das cargas externas
    atualizarPlanoEnergia();
    maquinaInvBaixa();
    controlarLampExt();
}

// ═══ BLOCO 24 — PREFERÊNCIAS E NVS FLASH ═══
// Flags da NVS em cache de RAM (antes liam a flash em toda requisicao web)
void carregarFlagsSetup() {
    prefs.begin("rrfs", true);
    wifiCfgCache = prefs.isKey("wifi_ok");
    credCache    = prefs.isKey("user");
    prefs.end();
}

bool existeCredenciais() { return credCache; }
bool existeWiFiConfig()  { return wifiCfgCache; }

// Assistente: Conta > BMS > Banco > Calibracao > Reles > WiFi
uint8_t obterSetupEtapa() {
    prefs.begin("rrfs", true);
    uint8_t e = prefs.getUChar("setup_etp", 0);
    prefs.end();
    return e;
}

void avancarSetupEtapa(uint8_t minima) {
    prefs.begin("rrfs", false);
    uint8_t atual = prefs.getUChar("setup_etp", 0);
    if (minima > atual) prefs.putUChar("setup_etp", minima);
    prefs.end();
}

String proximoPassoSetup() {
    uint8_t e = obterSetupEtapa();
    if (e < 1) return "/setup-bms";
    if (e < 2) return "/setup-banco";
    if (e < 3) return "/setup-calib";
    if (e < 4) return "/setup-reles";
    return "/setup-wifi";
}

void salvarCredenciais(const String& u, const String& p) {
    prefs.begin("rrfs",false);
    prefs.putString("user",u);
    prefs.putString("pass",p);
    prefs.end();
    credCache = true;
}

bool verificarLogin(const String& u, const String& p) {
    prefs.begin("rrfs",true);
    String su=prefs.getString("user",""), sp=prefs.getString("pass","");
    prefs.end();
    return (su==u && sp==p && su.length()>0);
}

void salvarWifi(const String& ssid, const String& pass,
                const String& ip,   const String& gw,
                const String& mask, const String& dns, bool ap) {
    prefs.begin("rrfs",false);
    prefs.putBool  ("usar_ap",   ap);
    prefs.putString("wifi_ssid", ssid);
    prefs.putString("wifi_pass", pass);
    prefs.putString("wifi_ip",   ip);
    prefs.putString("wifi_gw",   gw);
    prefs.putString("wifi_mask", mask);
    prefs.putString("wifi_dns",  dns);
    prefs.putBool  ("wifi_ok",   true);
    prefs.end();
    wifiCfgCache = true;
}

void carregarWifi(String& ssid, String& pass, String& ip,
                  String& gw,   String& mask,  String& dns, bool& ap) {
    prefs.begin("rrfs",true);
    ap   = prefs.getBool  ("usar_ap",   true);
    ssid = prefs.getString("wifi_ssid", "");
    pass = prefs.getString("wifi_pass", "");
    ip   = prefs.getString("wifi_ip",   "");
    gw   = prefs.getString("wifi_gw",   "");
    mask = prefs.getString("wifi_mask", "255.255.255.0");
    dns  = prefs.getString("wifi_dns",  "8.8.8.8");
    prefs.end();
}

void salvarConfigInversores() {
    prefs.begin("rrfs_inv", false);
    prefs.putBool ("inv_inva",  cfgInv.invertReleInvBaixa);
    prefs.putBool ("inv_lamp",  cfgInv.invertReleLampExt);
    prefs.putBool ("inv_jard",  cfgInv.invertReleLampJardim);
    prefs.putBool ("inv_fonte", cfgInv.invertReleFonte);
    prefs.putUChar("ver", 29);
    prefs.end();
}

void carregarConfigInversores() {
    prefs.begin("rrfs_inv", true);
    uint8_t ver = prefs.getUChar("ver", 0);
    cfgInv = {false, false, false, false};
    if (ver >= 25) {
        cfgInv.invertReleInvBaixa = prefs.getBool("inv_inva", false);
        cfgInv.invertReleLampExt  = prefs.getBool("inv_lamp", false);
    }
    if (ver >= 28) cfgInv.invertReleLampJardim = prefs.getBool("inv_jard",  false);
    if (ver >= 29) cfgInv.invertReleFonte      = prefs.getBool("inv_fonte", false);
    prefs.end();
    adicionarLog("Config reles v2.0");
}

void salvarLimiaresSinal() {
    prefs.begin("rrfs_lsig",false);
    prefs.putInt("lim_ac", limiarSinal.limiarAcMV);
    prefs.end();
}

void carregarLimiaresSinal() {
    prefs.begin("rrfs_lsig",true);
    limiarSinal.limiarAcMV = prefs.getInt("lim_ac", AC_LIMIAR_MV_DEFAULT);
    prefs.end();
}

void salvarLimiares() {
    prefs.begin("rrfs_lim",false);
    prefs.putFloat("lim_lamp", limiares.pctLampExt);
    prefs.putUChar("ver", 25);
    prefs.end();
}

void carregarLimiares() {
    prefs.begin("rrfs_lim",true);
    uint8_t ver=prefs.getUChar("ver",0);
    if (ver==25) limiares.pctLampExt = prefs.getFloat("lim_lamp", 20.0f);
    else         limiares.pctLampExt = 20.0f;
    prefs.end();
}

void carregarCalibSensores() {
    calibPainel = {PAINEL_OFFSET_MV, PAINEL_SENS_MV_A, true};
    prefs.begin("rrfs_cal",true);
    if (prefs.isKey("pn_off"))  calibPainel.offsetMV = prefs.getInt  ("pn_off",  calibPainel.offsetMV);
    if (prefs.isKey("pn_sens")) calibPainel.sensMvA  = prefs.getFloat("pn_sens", calibPainel.sensMvA);
    prefs.end();
}

// ═══ BLOCO 25 — WIFI (canal fixo do roteador, reconexao unica, anti-link-fantasma) ═══
#define WIFI_PING_INTERVALO_MS   10000UL
#define WIFI_PING_FALHAS_MAX     3
#define WIFI_ZUMBI_REBOOT_MS     1800000UL   // 30 min associado sem trafego: reinicia
#define WIFI_BLE_ESTAVEL_MS      20000UL     // BLE so inicia 20 s apos o WiFi conectar
#define WIFI_BLE_MAX_BLOQ_MS     120000UL    // nunca bloqueia o BLE por mais de 2 min

static uint8_t       gWifiCanal   = 0;
static unsigned long tRefreshAP   = 0;
static unsigned long tWifiOk      = 0;
static unsigned long tBloqBLE     = 0;

static volatile uint8_t  pingEstado = 0;     // 0 ocioso | 1 rodando | 2 ok | 3 falhou
static esp_ping_handle_t pingH      = nullptr;
static bool          wifiPingJaOk   = false;
static uint8_t       wifiPingFalhas = 0, wifiHardResets = 0, emergPingFalhas = 0;
static unsigned long tPingIni = 0, tZumbiDesde = 0;
static bool          wifiEvtReg = false;
static volatile uint8_t wifiUltMotivo = 0;
static volatile bool    wifiMotivoNovo = false;

static void aplicarIPFixoSTA() {
    if (gWifiIP.isEmpty()) return;
    IPAddress lIP, lGW, lMask, lDNS;
    if (!lIP.fromString(gWifiIP) || !lGW.fromString(gWifiGW) ||
        !lMask.fromString(gWifiMASK)) return;
    if (!lDNS.fromString(gWifiDNS)) lDNS.fromString("8.8.8.8");
    WiFi.config(lIP, lGW, lMask, lDNS);
}

static void wifiBegin() {
    if (gWifiCanal) WiFi.begin(gWifiSSID.c_str(), gWifiPASS.c_str(), gWifiCanal);
    else            WiFi.begin(gWifiSSID.c_str(), gWifiPASS.c_str());
}

static void wifiSalvarCanal(uint8_t ch) {
    if (ch == 0 || ch == gWifiCanal) return;
    gWifiCanal = ch;
    prefs.begin("rrfs", false);
    prefs.putUChar("wifi_ch", ch);
    prefs.end();
}

bool wifiEstavelParaBLE() {
    unsigned long agora = millis();
    bool ocupado = wifiReconectando || emergTentandoWifi ||
                   (!modoAP && WiFi.status() == WL_CONNECTED && tWifiOk != 0 &&
                    agora - tWifiOk < WIFI_BLE_ESTAVEL_MS);
    if (!ocupado) { tBloqBLE = 0; return true; }
    if (tBloqBLE == 0) tBloqBLE = agora ? agora : 1;
    return (agora - tBloqBLE >= WIFI_BLE_MAX_BLOQ_MS);
}

static bool subirSoftAP() {
    uint8_t ch = gWifiCanal ? gWifiCanal : 1;
    if ((WiFi.getMode() & WIFI_AP) == 0) {
        WiFi.mode(WIFI_AP_STA);
        delay(100);
    }
    WiFi.softAPConfig(AP_IP, AP_GW, AP_MASK);
    bool ok = WiFi.softAP(AP_SSID, nullptr, ch, 0, 4);
    if (!ok || WiFi.softAPIP() == IPAddress(0, 0, 0, 0)) {
        WiFi.mode(WIFI_OFF);
        delay(200);
        WiFi.mode(WIFI_AP_STA);
        delay(100);
        WiFi.softAPConfig(AP_IP, AP_GW, AP_MASK);
        ok = WiFi.softAP(AP_SSID, nullptr, ch, 0, 4);
    }
    return ok && WiFi.softAPIP() != IPAddress(0, 0, 0, 0);
}

void iniciarAPEmergencial() {
    wifiFalhasConsec  = 0;
    wifiReconectando  = false;
    tInicioRecon      = 0;
    emergTentandoWifi = false;
    tWifiPerdido      = 0;
    tWifiOk           = 0;
    tUltimoRetryEmerg = millis();
    tRefreshAP        = millis();

    WiFi.setAutoReconnect(false);
    WiFi.persistent(false);
    WiFi.disconnect(false, false);
    delay(100);
    esp_task_wdt_reset();

    WiFi.mode(WIFI_OFF);
    delay(300);
    esp_task_wdt_reset();
    WiFi.mode(WIFI_AP_STA);
    delay(100);
    WiFi.setSleep(true);          // BLE + WiFi exigem modem sleep ligado

    bool apOk = false;
    for (int t = 0; t < 3 && !apOk; t++) {
        apOk = subirSoftAP();
        if (!apOk) { delay(300); esp_task_wdt_reset(); }
    }

    dnsServer.stop();
    dnsServer.start(DNS_PORT, "*", AP_IP);
    modoAP = true;
    ledBlink();

    server.stop();
    delay(50);
    server.begin();

    if (apOk) adicionarLog("AP emergencial NO AR: RRFS Energia 10.0.0.1");
    else      adicionarLog("AP emergencial FALHOU, tentando de novo");
    esp_task_wdt_reset();
}

bool iniciarWiFiNB(const String& ssid, const String& pass,
                   const String& ip,   const String& gw,
                   const String& mask, const String& dns) {
    gWifiSSID=ssid; gWifiPASS=pass; gWifiIP=ip; gWifiGW=gw; gWifiMASK=mask; gWifiDNS=dns;

    prefs.begin("rrfs", true);
    gWifiCanal = prefs.getUChar("wifi_ch", 0);
    prefs.end();

    IPAddress lIP, lGW, lMask, lDNS;
    if (!lIP.fromString(ip))     return false;
    if (!lGW.fromString(gw))     return false;
    if (!lMask.fromString(mask)) return false;
    if (!lDNS.fromString(dns))   lDNS.fromString("8.8.8.8");

    WiFi.disconnect(true);
    WiFi.mode(WIFI_OFF);
    delay(100);
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(true);
    WiFi.setAutoReconnect(false);        // reconexao feita so por gerenciarWiFi()
    WiFi.persistent(false);
    WiFi.config(lIP, lGW, lMask, lDNS);
    wifiBegin();

    adicionarLog("WiFi conectando");
    ledBlink();
    unsigned long t = millis();
    while (WiFi.status()!=WL_CONNECTED && millis()-t<15000) {
        atualizarLED();
        esp_task_wdt_reset();
        delay(100);
    }
    if (WiFi.status()==WL_CONNECTED) {
        wifiSalvarCanal(WiFi.channel());
        snprintf(tempBuf, sizeof(tempBuf), "WiFi OK canal %d RSSI %d", (int)WiFi.channel(), (int)WiFi.RSSI());
        adicionarLog(tempBuf);
        server.stop();
        delay(50);
        server.begin();
        modoAP=false;
        wifiFalhasConsec=0;
        tWifiOk = millis();
        ledFixo(true);
        return true;
    }
    if (gWifiCanal) { gWifiCanal = 0; adicionarLog("WiFi: canal salvo falhou, varrendo canais"); }
    adicionarLog("WiFi FALHOU");
    return false;
}

void iniciarAP() {
    modoAP = true;
    WiFi.disconnect(true);
    WiFi.mode(WIFI_OFF);
    delay(100);
    WiFi.mode(WIFI_AP);
    WiFi.softAPConfig(AP_IP, AP_GW, AP_MASK);
    WiFi.softAP(AP_SSID);
    dnsServer.start(DNS_PORT, "*", AP_IP);
    adicionarLog("AP RRFS 10.0.0.1");
    logRAM();
    ledBlink();
}

// ping no gateway: detecta "associado mas sem trafego"
static void wifiEvento(arduino_event_id_t ev, arduino_event_info_t info) {
    if (ev == ARDUINO_EVENT_WIFI_STA_DISCONNECTED) {
        wifiUltMotivo  = info.wifi_sta_disconnected.reason;
        wifiMotivoNovo = true;
    }
}
static void pingOnSuccess(esp_ping_handle_t h, void* a) { pingEstado = 2; }
static void pingOnTimeout(esp_ping_handle_t h, void* a) { if (pingEstado != 2) pingEstado = 3; }
static void pingOnEnd(esp_ping_handle_t h, void* a)     { if (pingEstado == 1) pingEstado = 3; }

static void pingLimpar() {
    if (pingH) { esp_ping_stop(pingH); esp_ping_delete_session(pingH); pingH = nullptr; }
    pingEstado = 0;
}

static void pingIniciar(IPAddress alvo) {
    pingLimpar();
    ip_addr_t t;
    memset(&t, 0, sizeof(t));
    IP_ADDR4(&t, alvo[0], alvo[1], alvo[2], alvo[3]);
    esp_ping_config_t cfg = ESP_PING_DEFAULT_CONFIG();
    cfg.target_addr = t; cfg.count = 3; cfg.interval_ms = 500;
    cfg.timeout_ms = 1000; cfg.task_stack_size = 3072;
    esp_ping_callbacks_t cb;
    memset(&cb, 0, sizeof(cb));
    cb.on_ping_success = pingOnSuccess;
    cb.on_ping_timeout = pingOnTimeout;
    cb.on_ping_end     = pingOnEnd;
    pingEstado = 1;
    if (esp_ping_new_session(&cfg, &cb, &pingH) != ESP_OK) { pingH = nullptr; pingEstado = 0; return; }
    esp_ping_start(pingH);
}

// 0 = sem resultado | 1 = roteador respondeu | -1 = ciclo sem resposta
static int wifiVerificaLink(unsigned long agora) {
    if (WiFi.gatewayIP() == IPAddress(0, 0, 0, 0)) return 0;
    if (pingEstado == 1) {
        if (agora - tPingIni > 8000UL) { pingLimpar(); return -1; }
        return 0;
    }
    if (pingEstado == 2) { pingLimpar(); wifiPingJaOk = true; wifiPingFalhas = 0; return 1; }
    if (pingEstado == 3) { pingLimpar(); return -1; }
    if (tPingIni == 0 || agora - tPingIni >= WIFI_PING_INTERVALO_MS) {
        tPingIni = agora ? agora : 1;
        pingIniciar(WiFi.gatewayIP());
    }
    return 0;
}

static void wifiReiniciarSTA(const char* motivo) {
    snprintf(tempBuf, sizeof(tempBuf), "WiFi: reset radio (%s)", motivo);
    adicionarLog(tempBuf);
    pingLimpar();
    esp_task_wdt_reset();
    WiFi.disconnect(true, false);
    delay(100);
    WiFi.mode(WIFI_OFF);
    delay(300);
    esp_task_wdt_reset();
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(true);
    WiFi.setAutoReconnect(false);
    WiFi.persistent(false);
    aplicarIPFixoSTA();
    wifiBegin();
    esp_task_wdt_reset();
}

static void wifiResetContadores() {
    wifiPingFalhas = 0; wifiHardResets = 0; emergPingFalhas = 0; tZumbiDesde = 0;
    pingLimpar();
}

void gerenciarWiFi() {
    unsigned long agora = millis();
    if (agora - tUltimoCheckWifi < WIFI_CHECK_INTERVALO) return;
    tUltimoCheckWifi = agora;

    if (otaAtivo) return;

    if (!wifiEvtReg) { WiFi.onEvent(wifiEvento); wifiEvtReg = true; }
    if (wifiMotivoNovo) {
        wifiMotivoNovo = false;
        snprintf(tempBuf, sizeof(tempBuf), "WiFi: caiu, motivo %u RSSI %d",
                 (unsigned)wifiUltMotivo, (int)WiFi.RSSI());
        adicionarLog(tempBuf);
    }

    wifi_mode_t modoAtual = WiFi.getMode();

    // AP PURO (escolhido pelo usuario)
    if (modoAP && modoAtual == WIFI_AP) {
        if (WiFi.softAPIP() == IPAddress(0,0,0,0)) {
            adicionarLog("AP caiu: reiniciando");
            iniciarAP();
        }
        return;
    }

    // AP EMERGENCIAL (AP+STA tentando voltar ao roteador)
    if (modoAP) {
        if (modoAtual != WIFI_AP_STA || WiFi.softAPIP() == IPAddress(0,0,0,0)) {
            adicionarLog("AP emergencial fora do ar: subindo de novo");
            iniciarAPEmergencial();
            return;
        }

        if (WiFi.status() == WL_CONNECTED) {
            int r = wifiVerificaLink(agora);
            bool fechar = false;
            if (r == 1) {
                fechar = true;
            } else if (r == -1) {
                emergPingFalhas++;
                if (!wifiPingJaOk && emergPingFalhas >= 2) {
                    fechar = true;
                } else if (emergPingFalhas >= WIFI_PING_FALHAS_MAX) {
                    emergPingFalhas = 0;
                    adicionarLog("WiFi: associou sem trafego, tentando de novo");
                    WiFi.disconnect(false, false);
                    emergTentandoWifi = false;
                    tUltimoRetryEmerg = agora;
                    return;
                }
            }
            if (!fechar) return;

            wifiSalvarCanal(WiFi.channel());
            adicionarLog("WiFi: roteador voltou, encerrando AP emergencial");
            WiFi.softAPdisconnect(true);
            WiFi.mode(WIFI_STA);
            WiFi.setSleep(true);
            WiFi.setAutoReconnect(false);
            dnsServer.stop();
            modoAP = false;
            server.stop();
            delay(50);
            server.begin();
            ledFixo(true);
            tUltimaReconWifi2 = millis();
            tWifiOk           = millis();
            emergTentandoWifi = false;
            wifiFalhasConsec  = 0;
            tWifiPerdido      = 0;
            wifiResetContadores();
            return;
        }

        if (!emergTentandoWifi) {
            if (agora - tUltimoRetryEmerg >= WIFI_EMERG_RETRY_MS) {
                tUltimoRetryEmerg = agora;
                if (gWifiSSID.isEmpty()) return;
                emergTentandoWifi     = true;
                tInicioEmergTentativa = agora;
                pingLimpar();
                WiFi.setAutoReconnect(false);
                WiFi.disconnect(false, false);
                delay(50);
                aplicarIPFixoSTA();
                wifiBegin();
                adicionarLog("WiFi: tentando voltar ao roteador");
            } else if (WiFi.softAPgetStationNum() == 0 && agora - tRefreshAP >= 600000UL) {
                adicionarLog("AP: refresh preventivo do radio");
                iniciarAPEmergencial();
            }
            return;
        }

        if (agora - tInicioEmergTentativa >= WIFI_EMERG_JANELA_MS) {
            emergTentandoWifi = false;
            WiFi.disconnect(false, false);
            WiFi.setAutoReconnect(false);
            if (WiFi.softAPIP() == IPAddress(0,0,0,0)) {
                iniciarAPEmergencial();
                return;
            }
            adicionarLog("WiFi: roteador ausente, AP segue no ar");
        }
        return;
    }

    // STA NORMAL
    if (WiFi.status() == WL_CONNECTED) {
        if (tWifiOk == 0) tWifiOk = agora ? agora : 1;
        if (wifiReconectando) {
            wifiSalvarCanal(WiFi.channel());
            adicionarLog("WiFi: reconectado OK");
            server.stop();
            delay(50);
            server.begin();
            ledFixo(true);
            tUltimaReconWifi2 = millis();
        }
        wifiFalhasConsec = 0;
        wifiReconectando = false;
        tInicioRecon     = 0;
        tWifiPerdido     = 0;

        int r = wifiVerificaLink(agora);
        if (r == 1) {
            wifiHardResets = 0;
            tZumbiDesde    = 0;
        } else if (r == -1 && wifiPingJaOk) {
            wifiPingFalhas++;
            if (tZumbiDesde == 0) tZumbiDesde = agora;
            snprintf(tempBuf, sizeof(tempBuf), "WiFi: roteador sem resposta (%d/%d)",
                     wifiPingFalhas, WIFI_PING_FALHAS_MAX);
            adicionarLog(tempBuf);

            if (wifiPingFalhas >= WIFI_PING_FALHAS_MAX) {
                wifiPingFalhas = 0;
                wifiHardResets++;
                if (agora - tZumbiDesde >= WIFI_ZUMBI_REBOOT_MS) {
                    adicionarLog("WiFi: 30min sem trafego, reiniciando ESP");
                    salvarLogsPendentes(true);
                    padroesSalvarSeSujo(true);
                    delay(500);
                    ESP.restart();
                }
                if (wifiHardResets >= 2) {
                    adicionarLog("WiFi: link fantasma persiste, subindo AP");
                    iniciarAPEmergencial();
                    tUltimoRetryEmerg = millis() - (WIFI_EMERG_RETRY_MS - 8000UL);
                    return;
                }
                wifiReiniciarSTA("link sem trafego");
                tUltimoReconWifi = agora;
                tWifiOk = 0;
            }
        }
        return;
    }

    // STA desconectado
    pingLimpar();
    wifiPingFalhas = 0;
    tWifiOk = 0;

    if (tWifiPerdido == 0) {
        tWifiPerdido = agora ? agora : 1;
        tUltimoReconWifi = 0;                       // 1a tentativa imediata
        adicionarLog("WiFi: conexao perdida");
    }

    if (agora - tWifiPerdido >= WIFI_AP_APOS_MS || gWifiSSID.isEmpty()) {
        adicionarLog("WiFi: roteador fora, subindo AP");
        iniciarAPEmergencial();
        return;
    }

    if (agora - tUltimoReconWifi >= WIFI_RECON_INTERVALO) {
        tUltimoReconWifi = agora ? agora : 1;
        wifiFalhasConsec++;
        wifiReconectando = true;
        tInicioRecon     = agora;

        if (wifiFalhasConsec >= 3 && gWifiCanal) {
            gWifiCanal = 0;
            adicionarLog("WiFi: canal salvo descartado, varrendo");
        }
        if (wifiFalhasConsec % 3 == 0) {
            wifiReiniciarSTA("3 tentativas");
        } else {
            WiFi.disconnect(false, false);
            delay(50);
            aplicarIPFixoSTA();
            wifiBegin();
        }
        snprintf(tempBuf, sizeof(tempBuf), "WiFi: reconectando (%d)", wifiFalhasConsec);
        adicionarLog(tempBuf);
    }
}

// ═══ BLOCO 26 — FUNÇÕES AUXILIARES WEB ═══
static inline const char* tf(bool b) { return b ? "true" : "false"; }

const char* nomeEstadoBaixa(EstadoBaixa e) {
    switch (e) {
        case INV_A_DESLIGADO:    return "DESLIGADO";
        case INV_A_LIGADO:       return "LIGADO";
        case INV_A_DIAG_AGUARDA: return "AGUARD AC";
        case INV_A_DIAG_OFF:     return "PAUSA/RELIGA";
        default:                 return "?";
    }
}

void addf(String& c, const char* fmt, ...) {
    char buf[768];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    c += buf;
}

void htmlEsc(const char* s, String& out) {
    for (; *s; s++) {
        char ch = *s;
        if      (ch == '<') out += "&lt;";
        else if (ch == '>') out += "&gt;";
        else if (ch == '&') out += "&amp;";
        else if ((unsigned char)ch < 32) out += ' ';
        else out += ch;
    }
}

// Teste de rele: desliga tudo e liga so o rele k por TESTE_RELE_MS (0 inv, 1 clar, 2 jard, 3 fonte)
void iniciarTesteRele(int k) {
    modoTeste = true; tInicioTeste = millis(); TIMEOUT_TESTE_MS = TESTE_RELE_MS;
    desligarInvBaixa(); desligarLampExt(); desligarLampJardim(); desligarFonte();
    reTesteK = (int8_t)k; releSetK(k, true);
}

void verificarTimeoutTeste() {
    if (!modoTeste) return;
    if (millis() - tInicioTeste >= TIMEOUT_TESTE_MS) {
        modoTeste        = false;
        TIMEOUT_TESTE_MS = 30000UL;
        reTesteK         = -1;
        desligarInvBaixa(); desligarLampExt(); desligarLampJardim(); desligarFonte();
        maqBaixa.estado        = INV_A_DESLIGADO;
        maqBaixa.tInicioEstado = millis();
        adicionarLog("Modo teste: timeout");
    }
}

// ═══ BLOCO 27 — SETUP ═══
void setup() {
    esp_task_wdt_config_t wdt_config = {
        .timeout_ms    = 30000,
        .idle_core_mask = 0,
        .trigger_panic  = true
    };
    esp_task_wdt_init(&wdt_config);
    esp_task_wdt_add(NULL);
    esp_task_wdt_reset();

    logsCarregados = false;
    carregarLogsPersistentes();

    esp_err_t errNVS = nvs_flash_init();
    if (errNVS == ESP_ERR_NVS_NO_FREE_PAGES ||
        errNVS == ESP_ERR_NVS_NEW_VERSION_FOUND)
        adicionarLog("NVS aviso");

    carregarFlagsSetup();           // cache dos flags (conta / wifi) em RAM

    switch (esp_reset_reason()) {
        case ESP_RST_BROWNOUT: adicionarLog("RESET BROWNOUT"); break;
        case ESP_RST_PANIC:    adicionarLog("RESET PANIC");    break;
        case ESP_RST_TASK_WDT: adicionarLog("RESET WDT");     break;
        case ESP_RST_SW:       adicionarLog("Reset SW");       break;
        case ESP_RST_POWERON:  adicionarLog("Power ON");       break;
        default:
            snprintf(tempBuf,sizeof(tempBuf),"Reset %d",(int)esp_reset_reason());
            adicionarLog(tempBuf);
            break;
    }

    esp_task_wdt_reset();
    setupLED();
    setupBotao();
    carregarConfigInversores();
    setupReles();

    pinMode(PIN_SENSOR_PAINEL,  INPUT);
    pinMode(PIN_AC_SINAL_ALTA, INPUT);

    ledBlink();
    logRAM();
    esp_task_wdt_reset();

    carregarCalibSensores();
    carregarLimiaresSinal();
    carregarLimiares();
    carregarHistorico();
    carregarContadores();
    carregarConfigTempo();
    carregarConfigPrevisao();
    carregarEstatPrev();
    carregarConfigBMS();
    carregarConfigBanco();
    carregarConfigProtecao();
    carregarSaudeBateria();
    carregarPlanoEnergia();
    padFsIniciar();
    padCarregarArquivo();
    carregarConfigIlum();
    ilumHistCarregar();

    esp_task_wdt_reset();

    ultimoContagem = millis();
    tInicioSistema      = millis();
    sistemaEstabilizado = false;
    tUltimaReconWifi2   = 0;

    // WIFI: conecta normal OU sobe AP (configurado OU emergencial)
    bool usarAP = true;
    if (existeWiFiConfig()) {
        String ssid,pass,ip,gw,mask,dns;
        carregarWifi(ssid,pass,ip,gw,mask,dns,usarAP);
        esp_task_wdt_reset();
        if (!usarAP) {
            if (ssid.length() > 0 && iniciarWiFiNB(ssid,pass,ip,gw,mask,dns)) {
                // conectado
            } else {
                adicionarLog("WiFi boot falhou: subindo AP emergencial");
                iniciarAPEmergencial();   // sempre sobe o SSID "RRFS Energia"
            }
        }
    }
    esp_task_wdt_reset();
    if (usarAP) iniciarAP();

    if (!modoAP && cfgTempo.ntpAtivo) {
        esp_task_wdt_reset();
        sincronizarNTP();
    }

    if (cfgBMS.configurada) adicionarLog("BMS: aguardando conexao BLE no loop");

    esp_task_wdt_reset();
    configurarRotas();
    adicionarLog("Sistema pronto v2.0");
    logRAM();
    esp_task_wdt_reset();
}

// ═══ BLOCO 28 — LOOP ═══
void loop() {
    esp_task_wdt_reset();
    verificarReset();
    atualizarLED();

    if (otaPrepSolicitado) otaPrepararBLE();

    if (otaAtivo) {
        if (modoAP || WiFi.getMode()==WIFI_AP_STA)
            dnsServer.processNextRequest();
        server.handleClient();
        esp_task_wdt_reset();

        if (otaErro && !otaOk) {
            adicionarLog("OTA falhou: reiniciando");
            salvarLogsPendentes(true);
            delay(1500);
            ESP.restart();
        }
        unsigned long limite = otaUploadIniciado ? 20000UL : 60000UL;
        if (!otaOk && millis() - tOtaUltimo > limite) {
            adicionarLog("OTA: timeout, reiniciando");
            salvarLogsPendentes(true);
            Update.abort();
            delay(500);
            ESP.restart();
        }
        return;
    }

    verificarTimeoutTeste();

    if (modoAP || WiFi.getMode()==WIFI_AP_STA)
        dnsServer.processNextRequest();
    server.handleClient();
    esp_task_wdt_reset();

    unsigned long agora = millis();

    // ── Leitura sensores (500ms) ───────────────────────────────────────────
    if (agora - ultimaLeitura >= INTERVALO_LEITURA_MS) {
        ultimaLeitura = agora;

        esp_task_wdt_reset();
        lerSensores();
        server.handleClient();
        esp_task_wdt_reset();

        processarSinaisAnalogicos();
        server.handleClient();
        esp_task_wdt_reset();

        atualizarCalibracao();      // v2.0: calibracao automatica do sensor
        controlarEnergia();
        acumularEnergia();
        server.handleClient();
        esp_task_wdt_reset();
    }

    // ── Controle extra (1s) ────────────────────────────────────────────────
    if (agora - ultimoControle >= INTERVALO_CONTROLE_MS) {
        ultimoControle = agora;
        controlarLampExt();
        esp_task_wdt_reset();
        server.handleClient();
    }

    // ── BLE BMS ────────────────────────────────────────────────────────────
    gerenciarBLE();
    esp_task_wdt_reset();
    server.handleClient();

    // ── NTP (1 hora) ───────────────────────────────────────────────────────
    if (cfgTempo.ntpAtivo && !modoAP &&
        WiFi.status()==WL_CONNECTED &&
        agora - tUltimoNTP >= INTERVALO_NTP_MS) {
        sincronizarNTP();
        esp_task_wdt_reset();
    }

    // ── Previsão solar ─────────────────────────────────────────────────────
    if (!modoAP && WiFi.status()==WL_CONNECTED) {
        gerenciarPrevisao();
        esp_task_wdt_reset();
    }

    // ── WiFi ───────────────────────────────────────────────────────────────
    gerenciarWiFi();
    esp_task_wdt_reset();

    // ── Salvar logs (60s) ──────────────────────────────────────────────────
    salvarLogsPendentes();

    // ── Log RAM (10 min) ───────────────────────────────────────────────────
    {
        static unsigned long tRAM = 0;
        if (agora - tRAM >= 600000UL) {
            tRAM = agora;
            logRAM();
        }
    }

    esp_task_wdt_reset();
}

// ═══ BLOCO 29 — CSS RESPONSIVO ═══
static const char CSS[] PROGMEM = R"RAW(
body{background:#0d0d0d;color:#e0e0e0;font-family:Arial,sans-serif;margin:0;padding:10px}
.card{background:#1a1a1a;border:1px solid #333;border-radius:8px;padding:15px;max-width:520px;margin:0 auto}
h2{color:#4fc3f7;text-align:center;margin:0 0 15px;font-size:18px}
h3{color:#81d4fa;font-size:14px;margin:12px 0 8px;border-bottom:1px solid #333;padding-bottom:6px}
label{display:block;color:#90a4ae;font-size:12px;margin-top:10px;margin-bottom:3px}
input,select{width:100%;padding:9px;background:#111;border:1px solid #444;border-radius:4px;color:#e0e0e0;font-size:13px;box-sizing:border-box}
input:focus,select:focus{outline:none;border-color:#0277bd}
button{width:100%;padding:11px;margin-top:12px;background:#0277bd;color:#fff;border:none;border-radius:4px;font-size:14px;font-weight:bold;cursor:pointer}
button:hover{background:#039be5}
.btn-r{background:#c62828}.btn-r:hover{background:#ef5350}
.btn-g{background:#2e7d32}.btn-g:hover{background:#43a047}
.btn-o{background:#ef6c00}.btn-o:hover{background:#f57c00}
.btn-s{background:#546e7a}.btn-s:hover{background:#607d8b}
.btn-b{background:#4a148c}.btn-b:hover{background:#6a1b9a}
.btn-sm{font-size:12px;padding:8px}
.ok{background:#1b5e20;color:#a5d6a7;padding:10px;border-radius:4px;margin:8px 0;text-align:center}
.er{background:#b71c1c;color:#ef9a9a;padding:10px;border-radius:4px;margin:8px 0;text-align:center}
.wn{background:#e65100;color:#ffe0b2;padding:10px;border-radius:4px;margin:8px 0;text-align:center}
.nf{background:#0d47a1;color:#90caf9;padding:10px;border-radius:4px;margin:8px 0;font-size:12px;line-height:1.5}
.al{background:#4a0000;border:2px solid #c62828;color:#ef9a9a;padding:10px;border-radius:6px;margin:6px 0;font-size:12px}
.nav{display:flex;gap:4px;margin-top:12px;padding-top:10px;border-top:1px solid #333;flex-wrap:wrap}
.nav a{flex:1;min-width:36px;text-align:center;padding:9px 4px;background:#1e1e1e;color:#90a4ae;text-decoration:none;border-radius:4px;font-size:11px;border:1px solid #333}
.nav a.active{background:#0277bd;color:#fff;border-color:#0277bd}
.nav a:hover{background:#263238;color:#e0e0e0}
.sc{background:#111;border:1px solid #333;border-radius:6px;padding:10px;margin:6px 0}
.sc .lbl{color:#546e7a;font-size:11px;margin-bottom:4px}
.sc .val{color:#e0e0e0;font-size:20px;font-weight:bold}
.sc .sub{color:#78909c;font-size:11px;margin-top:2px}
.bb{background:#111;border:1px solid #333;border-radius:4px;height:18px;margin:6px 0;overflow:hidden}
.bv{height:100%;border-radius:4px;transition:width .5s;text-align:center;line-height:18px;font-size:11px;font-weight:bold;color:#fff}
.lb{color:#546e7a;font-size:10px;text-transform:uppercase;margin-top:15px;margin-bottom:4px}
.lbx{background:#000;border:1px solid #222;border-radius:4px;padding:8px;height:160px;overflow-y:auto;font-family:monospace;font-size:10px;color:#76ff03}
.ll{padding:2px 0;border-bottom:1px solid #0a0a0a}
.cg{border-radius:8px;border:2px solid #222;background:#111;padding:9px 11px;margin-bottom:5px}
.cr{display:flex;justify-content:space-between;align-items:center}
.cn{font-size:12px;color:#90a4ae}
.cs{font-size:13px;font-weight:bold}
.ci{font-size:10px;color:#546e7a;margin-top:5px;padding-top:5px;border-top:1px solid #1e1e1e}
.grid2{display:grid;grid-template-columns:1fr 1fr;gap:6px}
.grid3{display:grid;grid-template-columns:1fr 1fr 1fr;gap:6px}
.grid4{display:grid;grid-template-columns:1fr 1fr 1fr 1fr;gap:6px}
.pd{background:#0a1a0a;border:1px solid #1b5e20;border-radius:6px;padding:10px;margin:4px 0}
.pd .dt{font-size:11px;color:#43a047;font-weight:bold;margin-bottom:4px}
.pd .dv{font-size:18px;font-weight:bold;color:#a5d6a7}
.pd .ds{font-size:10px;color:#546e7a;margin-top:2px}
.sig-box{background:#111;border:1px solid #333;border-radius:6px;padding:10px;margin:5px 0}
.sig-lbl{font-size:11px;color:#90a4ae;font-weight:bold;margin-bottom:4px}
.sig-val{font-size:18px;font-weight:bold;margin:3px 0}
.sig-sub{font-size:10px;color:#546e7a}
.bms-card{background:#0a0a1a;border:2px solid #4a148c;border-radius:10px;padding:12px;margin:6px 0}
.bms-title{font-size:11px;color:#ce93d8;font-weight:bold;margin-bottom:8px}
.bms-val{font-size:20px;font-weight:bold;color:#e1bee7}
.bms-sub{font-size:10px;color:#7b1fa2;margin-top:3px}
.banco-card{background:#0a1a2a;border:2px solid #01579b;border-radius:10px;padding:12px;margin:6px 0}
.banco-title{font-size:11px;color:#81d4fa;font-weight:bold;margin-bottom:8px}
.banco-badge{display:inline-block;background:#01579b;color:#e1f5fe;font-size:16px;font-weight:bold;padding:6px 14px;border-radius:6px;letter-spacing:2px}
.pulse{animation:pulse 1s infinite}
@keyframes pulse{0%{opacity:1}50%{opacity:.5}100%{opacity:1}}
table.tb{width:100%;border-collapse:collapse;font-size:11px}
table.tb th{color:#546e7a;padding:4px;text-align:center}
table.tb td{padding:4px;text-align:center;border-top:1px solid #222}
a.dia{display:block;text-decoration:none;color:#e0e0e0}
)RAW";

// ═══ BLOCO 30 — HELPERS HTML ═══
static const char NAV_LOGS_JS[] PROGMEM =
    "<div class='lb'>📋 Logs</div>"
    "<div class='lbx' id='lb'><div style='color:#666'>...</div></div>"
    "</div>"
    "<script>"
    "function aL(){var x=new XMLHttpRequest();"
    "x.onreadystatechange=function(){if(x.readyState==4&&x.status==200){"
    "try{var d=document.getElementById('lb');"
    "var a=JSON.parse(x.responseText);var h='';"
    "for(var i=0;i<a.length;i++)h+='<div class=\"ll\">'+a[i]+'</div>';"
    "d.innerHTML=h||'<div style=\"color:#666\">Sem logs</div>';"
    "d.scrollTop=d.scrollHeight;}catch(e){}}};"
    "x.open('GET','/logs',true);x.send();}"
    "setInterval(aL,4000);aL();"
    "</script></body></html>";

static String navHtml() {
    String pag = server.uri();
    String n = F("<div class='nav'>");
    static const char* const lk[] = {"/","/bateria","/controle","/sensores","/previsao","/historico","/config"};
    static const char* const ic[] = {"📊","🔋","⚙️","🔍","☀️","📈","⚙️"};
    for (int i = 0; i < 7; i++) {
        n += "<a href='"; n += lk[i]; n += "' ";
        if (pag == lk[i]) n += "class='active'";
        n += ">"; n += ic[i]; n += "</a>";
    }
    n += F("</div>");
    return n;
}

String barraProgresso(float pct, const String& label) {
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    const char* cor = pct >= 50 ? "#2e7d32" : pct >= 25 ? "#ef6c00" : "#c62828";
    char buf[200];
    snprintf(buf, sizeof(buf),
        "<div class='bb'><div class='bv' style='width:%d%%;background:%s'>%d%%</div></div>",
        (int)pct, cor, (int)pct);
    String h = String(buf);
    if (label.length())
        h += "<div style='font-size:11px;color:#546e7a;text-align:center'>" + label + "</div>";
    return h;
}

String gerarPagina(const String& titulo, const String& conteudo, bool comNav) {
    String html;
    html.reserve(conteudo.length() + 3000);
    html  = F("<!DOCTYPE html><html><head>"
              "<meta charset='utf-8'>"
              "<meta name='viewport' content='width=device-width,initial-scale=1'>");
    html += "<title>" + titulo + "</title>";
    html += F("<style>");
    html += CSS;
    html += F("</style></head><body><div class='card'>");
    html += F("<h2>⚡ RRFS Energia v2.0</h2>");
    html += conteudo;
    if (comNav && logado) html += navHtml();
    html += FPSTR(NAV_LOGS_JS);
    return html;
}

void paginaInicio(const char* titulo) {
    server.setContentLength(CONTENT_LENGTH_UNKNOWN);
    server.send(200, "text/html;charset=utf-8", "");
    server.sendContent(F("<!DOCTYPE html><html><head><meta charset='utf-8'>"
        "<meta name='viewport' content='width=device-width,initial-scale=1'><title>"));
    server.sendContent(String(titulo));
    server.sendContent(F("</title><style>"));
    server.sendContent_P(CSS);
    server.sendContent(F("</style></head><body><div class='card'>"
                         "<h2>⚡ RRFS Energia v2.0</h2>"));
}

void paginaFim(bool comNav = true) {
    if (comNav && logado) server.sendContent(navHtml());
    server.sendContent_P(NAV_LOGS_JS);
    server.sendContent("");
}

// ═══ BLOCO 31 — API /dados (JSON, cache de 1 s) ═══
void handleDados() {
    if (!logado) { server.send(403); return; }
    static char buf[2000];
    static unsigned long tC = 0;
    unsigned long agora = millis();
    if (tC == 0 || agora - tC >= 1000UL) {
        tC = agora ? agora : 1;
        unsigned long tempoBaixa = (agora - maqBaixa.tInicioEstado) / 1000UL;
        EstimativaTempo tempo = calcularTempoRestante();
        float ahH = 0, ahR = 0;
        if (cfgPrevisao.ativa && previsao.valido) { ahH = getAhPrevHoraAtual(); ahR = getAhPrevRestanteDia(); }
        unsigned long tBMSSeg = dadosBMS.tUltimaDado > 0 ? (agora - dadosBMS.tUltimaDado) / 1000UL : 9999UL;
        float L = limiares.pctLampExt;
        snprintf(buf, sizeof(buf),
            "{\"ip\":%.2f,\"ic\":%.2f,\"ib\":%.2f,\"wp\":%.0f,\"wc\":%.0f,\"wb\":%.0f,"
            "\"v_banco\":%.2f,\"soc\":%.1f,\"ciclos\":%d,\"cap_banco\":%.2f,\"nS\":%d,\"nP\":%d,"
            "\"inva\":%s,\"le\":%s,\"lj\":%s,\"fo\":%s,"
            "\"est_baixa\":%d,\"nome_baixa\":\"%s\",\"tempo_baixa\":%lu,\"lig_baixa\":%d,\"fal_baixa\":%d,"
            "\"ac_baixa_mv\":%.0f,\"ac_baixa_ok\":%s,\"lim_lamp\":%.0f,\"lim_ac_baixa\":%d,"
            "\"tempo_val\":%s,\"tempo_h\":%d,\"tempo_m\":%d,\"tempo_carg\":%s,\"mv_painel\":%d,"
            "\"prev_ok\":%s,\"ah_prev_h\":%.2f,\"ah_prev_r\":%.2f,"
            "\"ntp\":%s,\"modo_teste\":%s,\"ram\":%.1f,\"uptime\":%lu,\"data_hora\":\"%s\","
            "\"bms_corr\":%.2f,\"bms_tensao\":%.2f,\"bms_soc\":%.1f,\"bms_ciclos\":%d,\"bms_cap\":%.2f,"
            "\"bms_valido\":%s,\"bms_t_seg\":%lu,\"ble_estado\":%d,\"ble_str\":\"%s\","
            "\"bms_cfg\":%s,\"bms_mac\":\"%s\",\"ble_falhas\":%d,"
            "\"reserva\":%.0f,\"prot\":%s,\"ah_disp\":%.1f,\"ah_falta\":%.1f,\"na_res\":%s,\"ctrl_a\":%.0f,"
            "\"prot_libera\":%.0f,\"lim_clar\":%.0f,\"lim_jard\":%.0f,\"lim_fonte\":%.0f,\"cal\":%d}",
            sensores.correntePainel, sensores.correnteCasa, sensores.correnteBateria,
            sensores.potenciaPainel, sensores.potenciaCasa, fabsf(sensores.potenciaBateria),
            sensores.tensaoBanco, sensores.socBMS, (int)sensores.ciclosBMS, sensores.capacidadeBanco,
            (int)banco.nS, (int)banco.nP,
            tf(estados.invBaixa), tf(estados.lampExt), tf(estados.lampJardim), tf(estados.fonte),
            (int)maqBaixa.estado, nomeEstadoBaixa(maqBaixa.estado), tempoBaixa,
            (int)maqBaixa.totalLigadas, (int)maqBaixa.totalFalhas,
            acBaixa.mediaMV, tf(acBaixa.presente), L, limiarSinal.limiarAcMV,
            tf(tempo.valido), tempo.horas, tempo.minutos, tf(tempo.carregando), sensores.sinalPainel_mV,
            tf(previsao.valido), ahH, ahR,
            tf(ntpSincronizado), tf(modoTeste), esp_get_free_heap_size() / 1024.0f, agora / 1000UL,
            formatarDataHora().c_str(),
            dadosBMS.corrente, dadosBMS.tensao, dadosBMS.soc, (int)dadosBMS.ciclos, dadosBMS.capacidadeAh,
            tf(dadosBMS.valido), tBMSSeg, (int)ctrlBLE.estado, statusBLEStr(),
            tf(cfgBMS.configurada), cfgBMS.macAddress, (int)ctrlBLE.falhasConsec,
            protecao.reservaPct, tf(protecao.ativa), tempo.ahDisp, tempo.ahFalta, tf(tempo.naReserva),
            cfgPrevisao.controladorA,
            protecao.reservaPct + PROT_HISTERESE_PCT,
            L + LAMP_HISTERESE_PCT,
            fminf(99.0f, L + LAMP_JARD_SOC_EXTRA_PCT) + LAMP_HISTERESE_PCT,
            fminf(99.0f, L + LAMP_FONTE_SOC_EXTRA_PCT) + LAMP_HISTERESE_PCT,
            (int)cal.fase);
    }
    server.send(200, "application/json", buf);
}

// ═══ BLOCO 32 — AUTENTICAÇÃO E SETUP ═══
void handleSetupLogin() {
    if (existeCredenciais() && existeWiFiConfig())
    { server.sendHeader("Location","/login"); server.send(302); return; }
    if (existeCredenciais() && !existeWiFiConfig())
    { server.sendHeader("Location", proximoPassoSetup()); server.send(302); return; }

    String msg = "";
    if (server.method() == HTTP_POST) {
        String u=server.arg("user"), p=server.arg("pass"), cf=server.arg("conf");
        if (u.length()<3)      msg = "<div class='er'>Min 3 chars usuario</div>";
        else if (p.length()<4) msg = "<div class='er'>Min 4 chars senha</div>";
        else if (p!=cf)        msg = "<div class='er'>Senhas nao conferem</div>";
        else {
            salvarCredenciais(u,p);
            logado = true;
            adicionarLog("Conta criada, iniciando assistente");
            server.sendHeader("Location","/setup-bms");
            server.send(302);
            return;
        }
    }
    String c = F("<div class='nf'>ℹ Primeiro acesso.</div><h3>🔐 Criar Conta</h3>");
    c += msg;
    c += F("<form method='POST' action='/setup-login'>"
    "<label>Usuario:</label><input type='text' name='user' maxlength='32' required autocomplete='off'>"
    "<label>Senha:</label><input type='password' name='pass' maxlength='32' required>"
    "<label>Confirmar:</label><input type='password' name='conf' maxlength='32' required>"
    "<button type='submit'>Criar →</button></form>");
    server.send(200,"text/html;charset=utf-8",gerarPagina("RRFS Energia - Setup",c,false));
}

void handleSetupWifi() {
    if (!existeCredenciais())
    { server.sendHeader("Location","/setup-login"); server.send(302); return; }
    if (!existeWiFiConfig()) {
        if (obterSetupEtapa() < 4)      // v2.0: Conta > BMS > Banco > Calibracao > Reles > WiFi
        { server.sendHeader("Location", proximoPassoSetup()); server.send(302); return; }
    } else if (!logado) {
        server.sendHeader("Location","/login"); server.send(302); return;
    }
    String msg = "";
    if (server.method() == HTTP_POST) {
        String modo = server.arg("modo");
        if (modo == "ap") {
            salvarWifi("","","","","","",true);
            server.send(200,"text/html;charset=utf-8",
                gerarPagina("RRFS Energia - Salvo",F("<div class='ok'>✓ Reiniciando...</div>"
                "<div class='nf'>SSID: <b>RRFS Energia</b> | IP: <b>10.0.0.1</b></div>"),false));
            delay(2000); ESP.restart(); return;
        }
        String ssid=server.arg("ssid"), wp=server.arg("wpass"),
               ip=server.arg("ip"),   gw=server.arg("gw"),
               mask=server.arg("mask"), dns=server.arg("dns");
        if (ssid.isEmpty())     msg="<div class='er'>Selecione uma rede</div>";
        else if (ip.length()<7) msg="<div class='er'>Informe o IP</div>";
        else if (gw.length()<7) msg="<div class='er'>Informe o Gateway</div>";
        else {
            salvarWifi(ssid,wp,ip,gw,mask,dns,false);
            server.send(200,"text/html;charset=utf-8",
                gerarPagina("RRFS Energia - Salvo","<div class='ok'>✓ Acesse: http://"+ip+
                "</div><div class='nf'>Reiniciando... o inversor sera ligado.</div>",false));
            delay(2000); ESP.restart(); return;
        }
    }
    static int16_t nRedes=-1; static bool scanIniciado=false;
    if (!scanIniciado) {
        if (WiFi.getMode()==WIFI_AP) { WiFi.mode(WIFI_AP_STA); delay(100); }
        if (WiFi.status()!=WL_CONNECTED) { WiFi.setAutoReconnect(false); WiFi.disconnect(); delay(100); }
        esp_task_wdt_reset();
        WiFi.scanDelete(); WiFi.scanNetworks(true,false,false,300);
        scanIniciado=true; nRedes=-1; adicionarLog("Scan WiFi iniciado");
    }
    nRedes = WiFi.scanComplete();
    String c = F("<div class='nf'>ℹ IP fixo obrigatorio.</div><h3>📶 Rede</h3>");
    c += msg;
    c += F("<form method='POST' action='/setup-wifi'>"
           "<label>Modo:</label>"
           "<select name='modo' id='modo' onchange='toggleModo()'>"
           "<option value='wifi'>Conectar ao WiFi</option>"
           "<option value='ap'>Ponto de Acesso</option></select>"
           "<div id='dw'><label>Rede:</label><select name='ssid'>");
    bool escaneando=false;
    if (nRedes==WIFI_SCAN_RUNNING) { c+=F("<option>Escaneando...</option>"); escaneando=true; }
    else if (nRedes==WIFI_SCAN_FAILED||nRedes==0) {
        c+=F("<option value=''>Nenhuma rede</option>");
        WiFi.scanDelete(); scanIniciado=false; nRedes=-1;
    } else if (nRedes>0) {
        for (int i=0;i<nRedes;i++) {
            const char* q=WiFi.RSSI(i)>-60?"Bom":WiFi.RSSI(i)>-75?"Regular":"Fraco";
            char b2[32]; snprintf(b2,sizeof(b2)," [%s %ddBm]",q,(int)WiFi.RSSI(i));
            c+="<option value='"+WiFi.SSID(i)+"'>"+WiFi.SSID(i)+String(b2)+"</option>";
        }
        WiFi.scanDelete(); scanIniciado=false; nRedes=-1;
    }
    c+=F("</select>"
         "<button type='button' class='btn-o btn-sm' onclick='location.reload()' style='margin-top:8px'>🔄 Atualizar</button>"
         "<label>Senha WiFi:</label><input type='password' name='wpass' placeholder='Vazio se aberta'>"
         "<label>IP Fixo:</label><input type='text' name='ip' required placeholder='192.168.1.100'>"
         "<label>Gateway:</label><input type='text' name='gw' required placeholder='192.168.1.1'>"
         "<label>Mascara:</label><input type='text' name='mask' required value='255.255.255.0'>"
         "<label>DNS:</label><input type='text' name='dns' required value='8.8.8.8'></div>"
         "<button type='submit' class='btn-g'>💾 Salvar</button></form>");
    if (logado) c+=F("<button onclick='location.href=\"/\"' class='btn-s' style='margin-top:8px'>← Voltar</button>");
    c+=F("<script>function toggleModo(){"
         "document.getElementById('dw').style.display="
         "document.getElementById('modo').value=='wifi'?'block':'none';}</script>");
    if (escaneando) c+=F("<script>setTimeout(function(){location.reload();},3000);</script>");
    server.send(200,"text/html;charset=utf-8",gerarPagina("RRFS Energia - Rede",c,false));
}

void handleLogin() {
    if (!existeCredenciais()) { server.sendHeader("Location","/setup-login"); server.send(302); return; }
    if (logado) { server.sendHeader("Location","/"); server.send(302); return; }
    String msg="";
    if (server.method()==HTTP_POST) {
        if (verificarLogin(server.arg("user"),server.arg("pass"))) {
            logado=true; adicionarLog("Login OK"); logRAM();
            server.sendHeader("Location","/"); server.send(302); return;
        }
        adicionarLog("Login FALHOU");
        msg=F("<div class='er'>✗ Usuario/senha incorretos</div>");
    }
    String c=F("<div class='nf'>🔐 Acesso seguro</div><h3>Entrar</h3>");
    c+=msg;
    c+=F("<form method='POST' action='/login'>"
         "<label>Usuario:</label><input type='text' name='user' required autocomplete='off'>"
         "<label>Senha:</label><input type='password' name='pass' required>"
         "<button type='submit'>🔓 Entrar</button></form>");
    server.send(200,"text/html;charset=utf-8",gerarPagina("RRFS Energia - Login",c,false));
}

void handleLogout() {
    if (logado) { adicionarLog("Logout"); logado=false; }
    server.sendHeader("Location","/login"); server.send(302);
}

// ═══ BLOCO 33 — ASSISTENTE: Conta > BMS > Banco > Calibração > Relés > WiFi ═══
String wizardPasso(int atual, const char* titulo) {
    char buf[96];
    snprintf(buf, sizeof(buf), "<div class='nf' style='text-align:center'>Passo %d de 5 — %s</div>",
             atual, titulo);
    return String(buf);
}

static void enviarScriptScanBMS(const char* acaoUrl) {
    String c = F("<script>var _poll=null;var _url='");
    c += acaoUrl;
    c += F("';"
 "function sel(mac){"
 "var f=document.createElement('form');f.method='POST';f.action=_url;"
 "var a=document.createElement('input');a.type='hidden';a.name='acao';a.value='salvar_mac';f.appendChild(a);"
 "var m=document.createElement('input');m.type='hidden';m.name='mac';m.value=mac;f.appendChild(m);"
 "document.body.appendChild(f);f.submit();}"
 "function iniciarScan(){"
 "document.getElementById('btnScan').disabled=true;"
 "document.getElementById('scan_st').textContent='Buscando... (ate 10s)';"
 "document.getElementById('scan_lista').innerHTML='';"
 "var x=new XMLHttpRequest();x.open('GET','/bms-scan',true);x.send();"
 "if(_poll)clearInterval(_poll);_poll=setInterval(lerLista,1500);}"
 "function lerLista(){var x=new XMLHttpRequest();"
 "x.onreadystatechange=function(){if(x.readyState==4&&x.status==200){"
 "try{var d=JSON.parse(x.responseText);rl(d);"
 "if(!d.scan){clearInterval(_poll);_poll=null;"
 "document.getElementById('btnScan').disabled=false;"
 "document.getElementById('scan_st').textContent=d.itens.length?"
 "'Concluido: '+d.itens.length+' dispositivo(s). ★ = provavel BMS':"
 "'Nenhum dispositivo. Feche o app da BMS e tente de novo.';}"
 "}catch(e){}}};x.open('GET','/bms-lista',true);x.send();}"
 "function rl(d){var el=document.getElementById('scan_lista');el.innerHTML='';"
 "var it=d.itens.slice();it.sort(function(a,b){return (b.jbd-a.jbd)||(b.rssi-a.rssi);});"
 "for(var i=0;i<it.length;i++){(function(o){"
 "var row=document.createElement('div');row.className='cg';"
 "row.style.borderColor=o.jbd?'#7b1fa2':'#222';"
 "var l=document.createElement('div');l.className='cr';"
 "var t=document.createElement('span');t.className='cn';"
 "t.textContent=(o.jbd?'★ ':'')+o.nome+' | '+o.mac+' | '+o.rssi+'dBm';"
 "var b=document.createElement('button');b.textContent='Usar';"
 "b.className='btn-g btn-sm';b.style.width='auto';b.style.marginTop='0';"
 "b.onclick=function(){sel(o.mac);};"
 "l.appendChild(t);l.appendChild(b);row.appendChild(l);el.appendChild(row);})(it[i]);}}"
 "</script>");
    server.sendContent(c);
}

static bool macValido(String& mac) {
    mac.trim(); mac.toUpperCase();
    if (mac.length() != 17) return false;
    for (int i = 0; i < 17; i++) {
        char ch = mac[i];
        if (i % 3 == 2) { if (ch != ':') return false; }
        else if (!isxdigit(ch)) return false;
    }
    return true;
}

static void aplicarMacBMS(const String& mac) {
    strncpy(cfgBMS.macAddress, mac.c_str(), sizeof(cfgBMS.macAddress) - 1);
    cfgBMS.macAddress[sizeof(cfgBMS.macAddress) - 1] = '\0';
    cfgBMS.configurada = true;
    salvarConfigBMS();
    desconectarBMS();
    bleManualOff = false;
    ctrlBLE.tUltimoTentativa = 0;
    ctrlBLE.falhasConsec     = 0;
    dadosBMS.valido          = false;
}

// ── Passo 1: BMS Bluetooth ──
void handleSetupBMS() {
    if (!existeCredenciais()) { server.sendHeader("Location","/setup-login"); server.send(302); return; }
    if (existeWiFiConfig()) {
        server.sendHeader("Location", logado ? "/bms" : "/login"); server.send(302); return;
    }
    String msg = "";
    if (server.method() == HTTP_POST) {
        String acao = server.arg("acao");
        if (acao == "salvar_mac") {
            String mac = server.arg("mac");
            if (!macValido(mac)) {
                msg = "<div class='er'>✗ MAC invalido. Formato: AA:BB:CC:DD:EE:FF</div>";
            } else {
                aplicarMacBMS(mac);
                adicionarLog("Setup: BMS selecionada");
                avancarSetupEtapa(1);
                server.sendHeader("Location","/setup-banco");
                server.send(302);
                return;
            }
        } else if (acao == "pular") {
            adicionarLog("Setup: BMS pulada");
            avancarSetupEtapa(1);
            server.sendHeader("Location","/setup-banco");
            server.send(302);
            return;
        }
    }
    paginaInicio("RRFS Energia - Setup BMS");
    String c = wizardPasso(1, "Conectar a Bateria (BMS)");
    c += msg;
    c += F("<h3>📡 Conectar a BMS Bluetooth</h3>"
           "<div class='nf' style='font-size:11px'>"
           "1) Ligue a bateria e feche o app LanmaoBMS no celular (ele trava a conexao).<br>"
           "2) Toque em <b>Buscar BMS</b> e escolha a sua na lista.<br>"
           "3) Se preferir, informe o MAC manualmente abaixo.</div>"
           "<button type='button' class='btn-b' id='btnScan' onclick='iniciarScan()'>🔍 Buscar BMS</button>"
           "<div id='scan_st' style='text-align:center;font-size:11px;color:#78909c;margin:6px 0'></div>"
           "<div id='scan_lista'></div>"
           "<details style='margin-top:8px'><summary style='font-size:12px;color:#78909c'>"
           "Informar MAC manualmente</summary>"
           "<form method='POST' action='/setup-bms'>"
           "<input type='hidden' name='acao' value='salvar_mac'>"
           "<label>MAC (AA:BB:CC:DD:EE:FF):</label>"
           "<input type='text' name='mac' maxlength='17' placeholder='AA:BB:CC:DD:EE:FF' "
           "style='font-family:monospace;text-transform:uppercase' required>"
           "<button type='submit' class='btn-b btn-sm'>💾 Salvar e continuar</button></form>"
           "</details>"
           "<form method='POST' action='/setup-bms' style='margin-top:14px'>"
           "<input type='hidden' name='acao' value='pular'>"
           "<button type='submit' class='btn-s btn-sm'>Pular por enquanto →</button></form>"
           "<div class='nf' style='font-size:10px'>Voce podera configurar a BMS depois, "
           "na pagina Config → BMS Bluetooth.</div>");
    server.sendContent(c);
    enviarScriptScanBMS("/setup-bms");
    paginaFim(false);
}

// ── Campos do banco (assistente e página Bateria) ──
static void campoBanco(String& c, const char* acaoUrl) {
    c += F("<form method='POST' action='");
    c += acaoUrl;
    c += F("'><input type='hidden' name='acao' value='config_banco'>"
           "<label>Modo de Configuracao:</label>"
           "<select name='modo' id='modo_select' onchange='mostrarCampos()'>");
    static const char* const nomesModo[] = {
        "", "1 - Unico (1 bateria)", "2 - Paralelo (nP)",
        "3 - Serie (nS)", "4 - Serie + Paralelo (nS x nP)"
    };
    for (int m = 1; m <= 4; m++)
        addf(c, "<option value='%d'%s>%s</option>", m, banco.modo == m ? " selected" : "", nomesModo[m]);
    c += F("</select>");

    addf(c, "<div id='modo1' class='nf' style='margin-top:12px;display:%s'>"
            "Sistema usa <b>1 bateria</b>. Valores direto da BMS.</div>",
            banco.modo == 1 ? "block" : "none");

    addf(c, "<div id='modo2' style='margin-top:12px;display:%s'>", banco.modo == 2 ? "block" : "none");
    c += F("<div class='nf' style='font-size:11px'>PARALELO: tensao constante | corrente x nP | capacidade x nP</div>"
           "<label>Baterias em paralelo (nP):</label>");
    addf(c, "<input type='number' name='nP_paralelo' min='1' max='8' value='%d'></div>", banco.nP);

    addf(c, "<div id='modo3' style='margin-top:12px;display:%s'>", banco.modo == 3 ? "block" : "none");
    c += F("<div class='nf' style='font-size:11px'>SERIE: tensao x nS | corrente constante | capacidade constante</div>"
           "<label>Baterias em serie (nS):</label>");
    addf(c, "<input type='number' name='nS_serie' min='1' max='8' value='%d'></div>", banco.nS);

    addf(c, "<div id='modo4' style='margin-top:12px;display:%s'>", banco.modo == 4 ? "block" : "none");
    c += F("<div class='nf' style='font-size:11px'>SERIE+PARALELO: tensao x nS | corrente x nP | capacidade x nP</div>"
           "<label>Baterias em serie (nS):</label>");
    addf(c, "<input type='number' name='nS_completo' min='1' max='8' value='%d'>", banco.nS);
    c += F("<label>Grupos em paralelo (nP):</label>");
    addf(c, "<input type='number' name='nP_completo' min='1' max='8' value='%d'></div>", banco.nP);
}

static const char JS_MOSTRAR_CAMPOS[] PROGMEM =
    "<script>function mostrarCampos(){var m=document.getElementById('modo_select').value;"
    "for(var i=1;i<=4;i++)document.getElementById('modo'+i).style.display=(m==String(i))?'block':'none';}"
    "</script>";

static bool aplicarFormBanco() {
    int modo = server.arg("modo").toInt();
    if (modo < 1 || modo > 4) return false;
    int nS = 1, nP = 1;
    if (modo == 2) nP = server.arg("nP_paralelo").toInt();
    else if (modo == 3) nS = server.arg("nS_serie").toInt();
    else if (modo == 4) { nS = server.arg("nS_completo").toInt(); nP = server.arg("nP_completo").toInt(); }
    if (nS < 1 || nS > 8) nS = 1;
    if (nP < 1 || nP > 8) nP = 1;
    banco.modo = modo; banco.nS = nS; banco.nP = nP; banco.configurado = true;
    salvarConfigBanco();
    calcularDadosBanco();
    return true;
}

// ── Passo 2: Banco ──
void handleSetupBanco() {
    if (!existeCredenciais()) { server.sendHeader("Location","/setup-login"); server.send(302); return; }
    if (existeWiFiConfig()) {
        server.sendHeader("Location", logado ? "/bateria" : "/login"); server.send(302); return;
    }
    if (obterSetupEtapa() < 1) { server.sendHeader("Location","/setup-bms"); server.send(302); return; }

    String msg = "";
    if (server.method() == HTTP_POST) {
        String acao = server.arg("acao");
        if (acao == "config_banco") {
            if (!aplicarFormBanco()) msg = "<div class='er'>Modo invalido (1-4)</div>";
            else {
                adicionarLog("Setup: banco configurado");
                avancarSetupEtapa(2);
                server.sendHeader("Location","/setup-calib");
                server.send(302);
                return;
            }
        } else if (acao == "pular") {
            adicionarLog("Setup: banco pulado");
            avancarSetupEtapa(2);
            server.sendHeader("Location","/setup-calib");
            server.send(302);
            return;
        }
    }
    paginaInicio("RRFS Energia - Setup Banco");
    String c = wizardPasso(2, "Configurar o Banco de Baterias");
    c += msg;
    c += F("<div class='nf' style='font-size:11px'>Diga como as baterias estao ligadas entre si. "
           "Isso ajusta tensao, corrente e capacidade total calculadas a partir da leitura da BMS.</div>");
    if (bmsFresca())
        addf(c, "<div class='sc' style='text-align:center'><div class='lbl'>BMS conectada</div>"
                "<div class='val' style='color:#43a047'>%.2fV | SOC %.0f%%</div></div>",
                dadosBMS.tensao, dadosBMS.soc);
    else
        c += F("<div class='wn' style='font-size:11px'>BMS ainda sem dados (ok, pode configurar mesmo assim).</div>");

    campoBanco(c, "/setup-banco");
    c += F("<button type='submit' class='btn-g' style='margin-top:16px'>💾 Salvar e continuar →</button></form>"
           "<form method='POST' action='/setup-banco' style='margin-top:14px'>"
           "<input type='hidden' name='acao' value='pular'>"
           "<button type='submit' class='btn-s btn-sm'>Pular por enquanto →</button></form>"
           "<div class='nf' style='font-size:10px'>Voce podera configurar o banco depois, "
           "na pagina Bateria.</div>");
    c += FPSTR(JS_MOSTRAR_CAMPOS);
    server.sendContent(c);
    paginaFim(false);
}

// ── UI da calibração automática (assistente e página Sensores) ──
static void htmlCalibUI(String& c, bool wizard) {
    c += F("<div class='grid2'>"
        "<div class='sc' style='text-align:center'><div class='lbl'>☀️ Corrente do Painel</div>"
        "<div id='cp_ip' class='val' style='color:#fdd835'>--</div></div>"
        "<div class='sc' style='text-align:center'><div class='lbl'>🔋 Corrente da Bateria</div>"
        "<div id='cp_ib' class='val' style='color:#4fc3f7'>--</div></div></div>"
        "<div class='bb'><div id='cp_bar' class='bv' style='width:0%'></div></div>"
        "<div id='cp_msg' style='text-align:center;font-size:12px;margin:6px 0;color:#90a4ae'>--</div>"
        "<div id='cp_inv' class='ok' style='display:none;font-size:12px'>🔎 O sistema detectou que o rele do inversor "
        "estava INVERTIDO e corrigiu. Confirme na proxima tela.</div>"
        "<button type='button' id='cp_btn' class='btn-g' onclick='calBtn()'>--</button>");
    c += wizard ? F("<script>var _auto=1;</script>") : F("<script>var _auto=0;</script>");
    c += F(R"JS(<script>
var _st=0,_started=false;
function $c(i){return document.getElementById(i);}
function cmd(a){var x=new XMLHttpRequest();x.open('POST','/calib-ctl',true);
 x.setRequestHeader('Content-Type','application/x-www-form-urlencoded');x.send('acao='+a);}
function calBtn(){if(_st>=1&&_st<=3)cmd('cancelar');else{_started=true;cmd('iniciar');}}
function pollC(){var x=new XMLHttpRequest();
 x.onreadystatechange=function(){if(x.readyState==4&&x.status==200){try{
  var d=JSON.parse(x.responseText);_st=d.fase;
  $c('cp_ip').textContent=d.ip.toFixed(2)+' A';$c('cp_ib').textContent=d.ib.toFixed(2)+' A';
  var m=d.msg,col='#90a4ae',pct=0,bt='▶ Iniciar calibracao',bc='btn-g';
  if(d.fase==0){if(_auto&&!_started){_started=true;cmd('iniciar');m='Iniciando...';}}
  else if(d.fase==3){pct=Math.round((d.tot-d.rest)/d.tot*100);col='#fdd835';m+=' — faltam '+d.rest+'s';}
  else if(d.fase==4){pct=100;col='#43a047';m='✓ '+m+' (erro '+d.err.toFixed(2)+' A)';}
  else if(d.fase==5){col='#ef5350';m='✗ '+m;}
  if(d.fase>=1&&d.fase<=3){bt='⏹ Cancelar';bc='btn-r';}
  else if(d.fase==5)bt='↻ Tentar de novo';else if(d.fase==4)bt='↻ Calibrar de novo';
  $c('cp_msg').innerHTML=m;$c('cp_msg').style.color=col;
  var b=$c('cp_bar');b.style.width=pct+'%';b.style.background=col;b.textContent=pct?pct+'%':'';
  var bb=$c('cp_btn');bb.textContent=bt;bb.className=bc;
  $c('cp_inv').style.display=d.inv?'block':'none';
  var nx=$c('cp_next');if(nx)nx.style.display=(d.fase==4)?'block':'none';
 }catch(e){}}};x.open('GET','/calib-status',true);x.send();}
setInterval(pollC,1000);pollC();
</script>)JS");
}

void handleCalibStatus() {
    if (!logado) { server.send(403); return; }
    unsigned long agora = millis();
    const unsigned long total = CAL_SETTLE_MS + CAL_VERIFICA_MS;
    long rest = 0;
    if (cal.fase == 3) { unsigned long d = agora - cal.tFase; rest = (d >= total) ? 0 : (long)((total - d) / 1000UL); }
    char buf[320];
    snprintf(buf, sizeof(buf),
        "{\"fase\":%d,\"msg\":\"%s\",\"ip\":%.2f,\"ib\":%.2f,\"rest\":%ld,\"tot\":%lu,\"tent\":%d,\"inv\":%s,\"err\":%.2f}",
        (int)cal.fase, cal.msg, sensores.correntePainel, sensores.correnteBateria, rest,
        total / 1000UL, (int)cal.tentativa, tf(cal.releInvertido), cal.erro);
    server.send(200, "application/json", buf);
}

void handleCalibCtl() {
    if (!logado) { server.send(403); return; }
    String a = server.arg("acao");
    if (a == "iniciar") calibIniciar();
    else if (a == "cancelar") calibCancelar();
    server.send(200, "application/json", "{\"ok\":true}");
}

// ── Relés: formulário de inversão + testar (assistente e Controle) ──
static void aplicarFormReles() {
    cfgInv.invertReleInvBaixa   = (server.arg("inv_inva")  == "1");
    cfgInv.invertReleLampExt    = (server.arg("inv_lamp")  == "1");
    cfgInv.invertReleLampJardim = (server.arg("inv_jard")  == "1");
    cfgInv.invertReleFonte      = (server.arg("inv_fonte") == "1");
    salvarConfigInversores();
    releAplicarTodos();
    adicionarLog("Inversao reles salva");
}

static void htmlReles(String& c, const char* acaoUrl, bool wizard) {
    static const char* const NOME[4]  = {"⚡ Inversor (GPIO26)", "💡 Claridade (GPIO33)", "🌿 Jardim (GPIO32)", "⛲ Fonte/Aquario (GPIO27)"};
    static const char* const CAMPO[4] = {"inv_inva", "inv_lamp", "inv_jard", "inv_fonte"};
    bool inv[4] = {cfgInv.invertReleInvBaixa, cfgInv.invertReleLampExt, cfgInv.invertReleLampJardim, cfgInv.invertReleFonte};
    c += "<form method='POST' action='"; c += acaoUrl; c += "'><input type='hidden' name='acao' value='reles'>";
    for (int k = 0; k < 4; k++) {
        c += "<div class='cg'><div class='cr'><span class='cn'>"; c += NOME[k];
        c += "</span><span id='rs"; c += String(k); c += "' class='cs'>--</span></div><label>Tipo do rele:</label><select name='";
        c += CAMPO[k]; c += "'>";
        c += inv[k] ? F("<option value='0'>Normal</option><option value='1' selected>Invertido</option>")
                    : F("<option value='0' selected>Normal</option><option value='1'>Invertido</option>");
        c += "</select><button type='button' class='btn-o btn-sm' onclick='testar("; c += String(k);
        c += ")'>🧪 Testar (liga 7s)</button>";
        if (k == 0) c += F("<div id='rs_ac' class='ci'>--</div>");
        c += "</div>";
    }
    if (wizard)
        c += F("<button type='submit' name='go' value='0' class='btn-o'>💾 Aplicar (para testar)</button>"
               "<button type='submit' name='go' value='1' class='btn-g'>✓ Confirmar e continuar →</button>");
    else
        c += F("<button type='submit' class='btn-g'>💾 Salvar inversao</button>");
    c += F("</form><div class='nf' style='font-size:11px'>Teste: o rele liga por 7 s. Se a carga NAO ligou "
           "(ou ligou quando devia estar desligada), escolha <b>Invertido</b> e aplique. "
           "No inversor, o sinal AC confirma se ele realmente energizou.</div>");
    c += F(R"JS(<script>
function $r(i){return document.getElementById(i);}
function testar(k){var x=new XMLHttpRequest();x.open('POST','/rele-teste?k='+k,true);x.send();}
function pR(){var x=new XMLHttpRequest();
 x.onreadystatechange=function(){if(x.readyState==4&&x.status==200){try{
  var d=JSON.parse(x.responseText),s=[d.inva,d.le,d.lj,d.fo];
  for(var k=0;k<4;k++)$r('rs'+k).innerHTML=s[k]?'<span style="color:#43a047">● LIGADO</span>':'<span style="color:#78909c">○ desligado</span>';
  var e=$r('rs_ac');if(e)e.innerHTML='Sinal AC do inversor: '+(d.ac_baixa_ok?'<b style="color:#43a047">presente</b>':'<b>ausente</b>')+
   ' ('+d.ac_baixa_mv.toFixed(0)+' mV)'+((d.modo_teste&&d.inva&&!d.ac_baixa_ok)?' — <span style="color:#ef6c00">aguardando energizar...</span>':'');
 }catch(e){}}};x.open('GET','/dados',true);x.send();}
setInterval(pR,1000);pR();
</script>)JS");
}

void handleReleTeste() {
    if (!logado) { server.send(403); return; }
    int k = server.arg("k").toInt();
    if (k < 0 || k > 3 || calibAtiva()) { server.send(400, "application/json", "{\"ok\":false}"); return; }
    iniciarTesteRele(k);
    server.send(200, "application/json", "{\"ok\":true}");
}

// ── Passo 3: Calibração automática do sensor do painel ──
void handleSetupCalib() {
    if (!existeCredenciais()) { server.sendHeader("Location","/setup-login"); server.send(302); return; }
    if (existeWiFiConfig())   { server.sendHeader("Location", logado ? "/sensores" : "/login"); server.send(302); return; }
    if (obterSetupEtapa() < 2){ server.sendHeader("Location","/setup-banco"); server.send(302); return; }

    if (server.method() == HTTP_POST) {
        String acao = server.arg("acao");
        if (acao == "continuar" || acao == "pular") {
            if (acao == "pular") calibCancelar();
            adicionarLog(acao == "pular" ? "Setup: calibracao pulada" : "Setup: calibracao concluida");
            avancarSetupEtapa(3);
            server.sendHeader("Location", "/setup-reles");
            server.send(302);
            return;
        }
    }
    paginaInicio("RRFS Energia - Setup Calibracao");
    String c = wizardPasso(3, "Calibrar o Sensor do Painel (automatico)");
    c += F("<div class='nf' style='font-size:12px;line-height:1.6'>"
           "O sistema <b>desliga o inversor</b> sozinho (so o controlador de carga e a bateria ficam ativos), "
           "espera o sol carregar a bateria, calibra e <b>confirma por 30 s</b> comparando painel x bateria. "
           "Se o inversor estiver energizado com o rele em OFF, o sistema detecta o <b>rele invertido</b> e corrige.<br>"
           "Precisa de sol. Sem sol agora? Toque em Pular e calibre depois na pagina Sensores.</div>");
    htmlCalibUI(c, true);
    c += F("<div id='cp_next' style='display:none'><form method='POST' action='/setup-calib'>"
           "<input type='hidden' name='acao' value='continuar'>"
           "<button type='submit' class='btn-g'>✓ Calibrado, continuar →</button></form></div>"
           "<form method='POST' action='/setup-calib' style='margin-top:10px'>"
           "<input type='hidden' name='acao' value='pular'>"
           "<button type='submit' class='btn-s btn-sm'>Pular por enquanto →</button></form>");
    server.sendContent(c);
    paginaFim(false);
}

// ── Passo 4: Relés ──
void handleSetupReles() {
    if (!existeCredenciais()) { server.sendHeader("Location","/setup-login"); server.send(302); return; }
    if (existeWiFiConfig())   { server.sendHeader("Location", logado ? "/controle" : "/login"); server.send(302); return; }
    if (obterSetupEtapa() < 3){ server.sendHeader("Location","/setup-calib"); server.send(302); return; }

    String msg = "";
    if (server.method() == HTTP_POST && server.arg("acao") == "reles") {
        aplicarFormReles();
        if (server.arg("go") == "1") {
            avancarSetupEtapa(4);
            adicionarLog("Setup: reles confirmados");
            server.sendHeader("Location", "/setup-wifi");
            server.send(302);
            return;
        }
        msg = "<div class='ok'>✓ Aplicado. Use Testar para conferir.</div>";
    }
    paginaInicio("RRFS Energia - Setup Reles");
    String c = wizardPasso(4, "Configurar os Reles");
    c += msg;
    if (releInvAutoCorrigido)
        c += F("<div class='ok' style='font-size:12px'>🔎 Na calibracao o sistema detectou que o rele do inversor estava "
               "<b>invertido</b> e ja ajustou para <b>Invertido</b>. Confira abaixo e confirme.</div>");
    c += F("<div class='nf' style='font-size:11px'>O inversor ainda esta <b>desligado</b>. Ele so liga depois que "
           "a configuracao do WiFi for salva. Teste cada rele: se algum estiver ao contrario, mude para Invertido.</div>");
    htmlReles(c, "/setup-reles", true);
    server.sendContent(c);
    paginaFim(false);
}

// ═══ BLOCO 34 — DASHBOARD (/) ═══
void handleRoot() {
    if (!existeCredenciais()) { server.sendHeader("Location","/setup-login"); server.send(302); return; }
    if (!existeWiFiConfig())  { server.sendHeader("Location", proximoPassoSetup()); server.send(302); return; }
    if (!logado)              { server.sendHeader("Location","/login");        server.send(302); return; }

    paginaInicio("RRFS Energia - Painel");

    if (!cfgBMS.configurada)
        server.sendContent(F("<div class='wn' style='font-size:11px'>📍 BMS nao configurada. "
             "<a href='/bms' style='color:#ffe0b2'>Configurar BMS</a></div>"));

    server.sendContent(F("<div style='display:flex;justify-content:space-between;align-items:center;"
         "font-size:11px;color:#546e7a;margin-bottom:6px'>"
         "<span id='dh_txt'>⏱️ --/--/---- --:--</span>"
         "<span id='upd_ind' style='color:#43a047;font-size:10px'>• ao vivo</span></div>"));

    // Banco de baterias
    server.sendContent(F("<h3>🔋 Banco de Baterias</h3>"
         "<div class='banco-card'>"
         "<div class='banco-title'>⚡ Configuracao do Banco</div>"
         "<div class='cr' style='margin-bottom:8px'>"
         "<div id='banco_badge' class='banco-badge'>--</div>"
         "<div style='text-align:right'>"
         "<div style='font-size:10px;color:#546e7a'>Total baterias</div>"
         "<div id='banco_total' style='font-size:16px;font-weight:bold;color:#4fc3f7'>--</div>"
         "</div></div>"
         "<div class='grid4'>"
         "<div style='text-align:center'><div style='font-size:9px;color:#7b1fa2'>SOC</div>"
         "<div id='bms_soc' class='bms-val' style='font-size:18px'>--</div><div class='bms-sub'>%</div></div>"
         "<div style='text-align:center'><div style='font-size:9px;color:#546e7a'>Tensao</div>"
         "<div id='banco_v' style='font-size:18px;font-weight:bold;color:#4fc3f7'>--</div>"
         "<div style='font-size:9px;color:#546e7a'>V</div></div>"
         "<div style='text-align:center'><div style='font-size:9px;color:#546e7a'>Corrente</div>"
         "<div id='banco_i' style='font-size:18px;font-weight:bold'>--</div>"
         "<div style='font-size:9px;color:#546e7a'>A</div></div>"
         "<div style='text-align:center'><div style='font-size:9px;color:#546e7a'>Ciclos</div>"
         "<div id='bms_ciclos' style='font-size:18px;font-weight:bold;color:#90a4ae'>--</div>"
         "<div style='font-size:9px;color:#546e7a'>BMS</div></div>"
         "</div>"
         "<div class='bb' style='margin-top:8px'><div id='soc_bv' class='bv' style='width:0%'>0%</div></div>"
         "<div class='grid2' style='margin-top:6px'>"
         "<div style='text-align:center'><div style='font-size:9px;color:#546e7a'>Capacidade</div>"
         "<div id='banco_cap' style='font-size:14px;font-weight:bold'>--</div></div>"
         "<div style='text-align:center'><div style='font-size:9px;color:#546e7a'>⚡ Potencia</div>"
         "<div id='banco_w' style='font-size:14px;font-weight:bold;color:#fdd835'>--</div></div>"
         "</div>"
         "<div id='banco_dir' style='text-align:center;margin-top:6px;font-size:12px'>--</div>"
         "<div id='ble_status' style='text-align:center;font-size:10px;color:#546e7a;margin-top:4px'>BLE: --</div>"
         "</div>"));

    // Autonomia
    server.sendContent(F("<div class='pd' style='margin:6px 0;border-color:#01579b;background:#0a1a2a'>"
         "<div id='tempo_ico' class='dt' style='color:#81d4fa'>⏱️ Autonomia</div>"
         "<div id='tempo_txt' class='dv' style='color:#e1f5fe'>--</div>"
         "<div id='tempo_sub' class='ds'>calculando...</div></div>"));

    // Iluminação / fonte
    enviarCardIluminacao();

    // Saúde da bateria
    server.sendContent(F("<div class='pd' style='margin:6px 0;border-color:#00695c;background:#06181a'>"
         "<div class='dt' style='color:#4db6ac'>🩺 Saude da Bateria</div>"
         "<div id='sd_geral' class='dv' style='font-size:15px'>--</div>"
         "<div class='grid2' style='margin-top:6px'>"
         "<div class='sc' style='text-align:center;padding:8px'><div class='lbl'>Capacidade (BMS)</div>"
         "<div id='sd_cap' style='font-size:16px;font-weight:bold'>--</div>"
         "<div id='sd_cap_s' class='sub'>--</div></div>"
         "<div class='sc' style='text-align:center;padding:8px'><div class='lbl'>Resistencia interna</div>"
         "<div id='sd_ri' style='font-size:16px;font-weight:bold'>--</div>"
         "<div id='sd_ri_s' class='sub'>--</div></div></div>"
         "<div class='ds' style='margin-top:6px'><a href='/saude' style='color:#4db6ac'>Ver detalhes e evolucao</a></div></div>"));
    server.sendContent(F(R"JS(<script>
var _SC=['#43a047','#9ccc65','#ef6c00','#ef5350'];
function _s(i,t){var e=document.getElementById(i);if(e)e.innerHTML=t;}
function atualizarSaude(s){
 var cg=s.lg>=0?_SC[s.lg]:'#78909c';
 _s('sd_geral','<span style="color:'+cg+'">'+(s.lg>=0?s.g_txt:'Coletando dados')+'</span>');
 if(s.cap_ok){
  _s('sd_cap','<span style="color:'+_SC[s.lc]+'">'+s.soh.toFixed(0)+'%</span>');
  _s('sd_cap_s',s.cap_med.toFixed(0)+' de '+s.cap_nom.toFixed(0)+' Ah | '+s.c_txt);
 }else{
  _s('sd_cap','--');
  _s('sd_cap_s',s.jan?('medindo: '+s.jan_ini+'% → '+s.jan_soc+'% ('+s.jan_ah.toFixed(1)+' Ah)'):('aguardando janela de 20% de SOC ('+s.n_cap+'/2)'));
 }
 if(s.ri_ok){
  var cr=s.lr>=0?_SC[s.lr]:'#e0e0e0';
  _s('sd_ri','<span style="color:'+cr+'">'+s.ri.toFixed(1)+' mΩ</span>');
  _s('sd_ri_s',s.ri_base_ok?('ref '+s.ri_base.toFixed(1)+' mΩ | '+s.ri_ratio.toFixed(2)+'x | '+s.r_txt):('medindo referencia ('+s.ri_n+'/8)'));
 }else{
  _s('sd_ri','--');
  _s('sd_ri_s','aguardando uma variacao forte de corrente');
 }
}
function aSd(){var x=new XMLHttpRequest();
 x.onreadystatechange=function(){if(x.readyState==4&&x.status==200){
  try{atualizarSaude(JSON.parse(x.responseText));}catch(e){}}};
 x.open('GET','/saude-dados',true);x.send();}
setInterval(aSd,10000);aSd();
</script>)JS"));

    // Planejador de energia
    server.sendContent(F("<div id='plano_box' class='pd' style='margin:6px 0;border-color:#7b1fa2;background:#12081a'>"
    "<div id='plano_tit' class='dt' style='color:#ce93d8'>🧠 Planejador de energia</div>"
    "<div id='plano_txt' class='dv' style='font-size:14px;color:#e1bee7'>--</div>"
    "<div id='plano_det' class='ds' style='font-size:11px;line-height:1.5'></div>"
    "<div id='plano_ps' class='ds' style='font-size:11px;line-height:1.6;margin-top:8px;padding:8px;"
    "border:1px solid #4a148c;border-radius:6px;background:#0d0615'>🧩 carregando...</div>"
    "<div id='plano_pad' class='ds' style='font-size:11px;line-height:1.5;margin-top:6px;color:#b39ddb'></div>"
    "<div id='plano_tips' class='ds' style='font-size:11px;line-height:1.5;margin-top:6px'></div>"
    "</div>"));
    server.sendContent(F(R"JS(<script>
function $p(i){return document.getElementById(i);}
function hh(h){return (h<10?'0':'')+h+'h';}
function qd(dd,h){return (dd==0?'hoje ':dd==1?'amanha ':'em 2 dias ')+hh(h);}
function fd(s){s=Math.round(s);
 if(s>=3600)return Math.floor(s/3600)+'h'+('0'+Math.floor((s%3600)/60)).slice(-2)+'m';
 if(s>=60)return Math.floor(s/60)+'min';return s+'s';}
function statusPadrao(p){
 var vb=p.vb>1?p.vb:12,t='',d='';
 var bs='Base: <b>'+p.pbase.toFixed(1)+' A</b> ('+Math.round(p.pbase*vb)+' W) | flutuacao ±'+p.pdev.toFixed(1)+' A | evento acima de +'+p.pthr.toFixed(1)+' A';
 if(p.ps==0){t='<span style="color:#78909c">⚪ Detector aguardando</span>';d='Precisa de BMS com dados e relogio NTP sincronizado.';}
 else if(p.ps==1){t='<span style="color:#fdd835">☀️ Sobra solar — aprendizado pausado</span>';d='O consumo agora sai dos paineis, nao da bateria. Nada e registrado nem aprendido.';}
 else if(p.ps==2){t='<span style="color:#90a4ae">⏳ Estabilizando</span>';d='Uma carga mudou de estado: aguardando a corrente assentar (ate ~75 s).';}
 else if(p.ps==3){t='<span style="color:#43a047">🟢 Corrente estavel</span>';d=bs+'<br>Uso normal da casa, nenhum equipamento forte ligado.';}
 else if(p.ps==4){t='<span style="color:#fdd835">🟡 Corrente subindo — confirmando</span>';d=bs+'<br>Se ficar acima por 6 s vira um evento.';}
 else if(p.ps==5){t='<span style="color:#4fc3f7">🔵 Padrao conhecido #'+p.pk+' em andamento</span>';
  d='Agora: <b>+'+p.pe.toFixed(1)+' A</b> (~'+Math.round(p.pe*vb)+' W) acima da base, ha '+fd(p.pt)+'.<br>Padrao salvo: +'+p.pcA.toFixed(1)+' A por ~'+fd(p.pcD)+'. Consumo temporario ja conhecido.<br>'+bs;}
 else{t='<span style="color:#ce93d8">🟣 Corrente NOVA — aprendendo</span>';
  d='Agora: <b>+'+p.pe.toFixed(1)+' A</b> (~'+Math.round(p.pe*vb)+' W) acima da base, ha '+fd(p.pt)+'.<br>Nao bate com nenhum padrao salvo. Sera registrada ao terminar.<br>'+bs;}
 return '<b>🧩 Corrente da casa agora:</b> '+t+'<br>'+d;
}
function atualizarPlano(p){
 var vb=p.vb>1?p.vb:12;
 function w(a){return Math.round(a*vb)+' Wh';}
 var tx='',dt='',tp='',pd='';
 if(p.est==-1&&!p.sobra){
  var m=['','ative a previsao solar (pagina ☀️)','BMS sem dados','ative o NTP (relogio)','medindo o consumo...','aprendendo a rotina: '+p.pad_h+' de '+p.pad_min+' h de dados (as cargas externas ainda nao serao bloqueadas)'];
  tx='Aguardando dados';dt=m[p.sm]||'';
 }else if(p.est==-2){
  tx='<span style="color:#ef5350">⚠️ Protecao da bateria ativa</span>';
  dt='SOC '+p.soc.toFixed(0)+'% abaixo da reserva: inversor e cargas externas desligados. Religa quando o SOC subir.';
 }else if(p.sobra){
  var pot=(p.prev_a>p.ic)?Math.round((p.prev_a-p.ic)*vb):0;
  tx='<span style="color:#43a047">☀️ Sobra de energia solar — aproveite!</span>';
  dt='Bateria cheia ('+p.soc.toFixed(0)+'%) e os paineis cobrem a casa (painel '+p.ip.toFixed(1)+' A | casa '+p.ic.toFixed(1)+' A).<br>O consumo agora sai da <b>sobra dos paineis</b>; nenhuma economia e necessaria.'+(pot>0?'<br>Os paineis ainda podem entregar ate ~<b>'+pot+' W</b> a mais (previsao desta hora).':'');
  tp='<b>☀️ Aproveite enquanto o sol esta forte:</b><br>• Maquina de lavar/secar, ferro, forno e micro-ondas.<br>• Bomba d\'agua, aspirador.<br>• Carregue notebooks, celulares e ferramentas.<br>• Ar-condicionado/ventilador: pre-resfrie a casa.';
  pd='🧩 Padroes: aprendizado pausado durante a sobra.';
 }else{
  var c='Consumo base da casa: '+p.cons_a.toFixed(1)+' A ('+Math.round(p.cons_a*vb)+' W)';
  if(p.hist&&p.pico_h>=0)c+=' | maior consumo costuma ser as '+hh(p.pico_h)+' ('+p.pico_a.toFixed(1)+' A)';
  if(p.est==0){
   tx='<span style="color:#43a047">✓ Energia suficiente</span> — tudo liberado';
   dt='Menor sobra prevista: '+p.c_min.toFixed(1)+' Ah acima da reserva ('+qd(p.c_fd,p.c_fh)+').<br>Ate la: consumo previsto '+p.c_cons.toFixed(1)+' Ah ('+w(p.c_cons)+') | geracao prevista '+p.c_ger.toFixed(1)+' Ah ('+w(p.c_ger)+').<br>'+c;
  }else if(p.est==1){
   var nm=['','jardim','jardim + fonte','jardim + fonte + claridade'][p.niv]||'cargas externas';
   tx='<span style="color:#ef6c00">💡 Desligado para economizar: '+nm+'</span>';
   var a1=p.c_min<0?'faltariam '+(-p.c_min).toFixed(1)+' Ah (bateria na reserva '+(p.c_lh>=0?qd(p.c_ld,p.c_lh):'')+')':'sobraria so '+p.c_min.toFixed(1)+' Ah';
   dt='Motivo: tudo ligado, '+a1+' ate '+qd(p.c_fd,p.c_fh)+'.<br>Demanda prevista: '+p.c_cons.toFixed(1)+' Ah ('+w(p.c_cons)+') | geracao prevista: '+p.c_ger.toFixed(1)+' Ah ('+w(p.c_ger)+').<br>Com o corte: sobra minima de '+p.s_min.toFixed(1)+' Ah → <b>suficiente</b>.<br>'+(p.analis?'<span style="color:#fdd835">🔎 Analisando: confirmando com o consumo real...</span>':'<span style="color:#43a047">✓ Confirmado: o corte foi suficiente.</span>')+'<br>'+c;
  }else{
   var meta=Math.max(0,p.cons_a-p.red_a);
   if(p.red_a<0.05||p.falta_ah<=0){
    tx='<span style="color:#fdd835">🔎 Reavaliando: o cenario melhorou</span>';
    dt='A previsao ja nao mostra falta de energia. Confirmando antes de liberar tudo.<br>'+c;
   }else{
    tx='<span style="color:#ef5350">⚠️ Economize energia ate '+qd(p.s_fd,p.s_fh)+'</span>';
    dt='Mesmo sem cargas externas faltam '+p.falta_ah.toFixed(1)+' Ah ate '+qd(p.s_fd,p.s_fh)+(p.s_lh>=0?' (bateria chegaria na reserva '+qd(p.s_ld,p.s_lh)+')':'')+'.<br>Demanda prevista: '+p.s_cons.toFixed(1)+' Ah ('+w(p.s_cons)+') | geracao prevista: '+p.s_ger.toFixed(1)+' Ah ('+w(p.s_ger)+').<br><b>Reduza ~'+p.red_a.toFixed(1)+' A (~'+Math.round(p.red_w)+' W)</b>: de '+p.cons_a.toFixed(1)+' A para no maximo '+meta.toFixed(1)+' A ('+Math.round(meta*vb)+' W).<br>'+c;
    tp='<b>💡 Dicas ate '+qd(p.s_fd,p.s_fh)+':</b><br>• Evite forno, micro-ondas, panela eletrica e maquina de lavar ate depois das '+hh(p.s_fh)+'.<br>• Geladeira: regule para menos frio e evite abrir a porta.<br>• Desligue TV, computador e carregadores sem uso.<br>• Evite ar-condicionado e aquecedores; apague luzes desnecessarias.';
   }
  }
  if(p.pad)pd='🧩 Padroes: '+p.pad_dias+' dia(s) aprendidos, '+p.pad_n+' tipo(s) de uso forte. Ainda esperados hoje: <b>'+p.ev_rest.toFixed(1)+' Ah</b> ('+w(p.ev_rest)+').';
  else pd='🧩 Padroes: coletando rotina ('+p.pad_h+' de '+p.pad_min+' h). Ate la o planejador nao desliga as cargas externas.';
 }
 if(p.x_h>=0&&!p.sobra)pd+='<br>☀️ Proxima sobra de energia prevista: <b>'+qd(p.x_d,p.x_h)+'</b>.';
 $p('plano_txt').innerHTML=tx;$p('plano_det').innerHTML=dt;
 $p('plano_tips').innerHTML=tp;$p('plano_pad').innerHTML=pd;
 $p('plano_ps').innerHTML=statusPadrao(p);
}
function aPl(){var x=new XMLHttpRequest();
 x.onreadystatechange=function(){if(x.readyState==4&&x.status==200){try{atualizarPlano(JSON.parse(x.responseText));}catch(e){}}};
 x.open('GET','/plano',true);x.send();}
setInterval(aPl,5000);aPl();
function atualizarPS(s){
 var e=$p('prev_acc');if(!e)return;
 if(s.acc<0){e.innerHTML='🎯 Precisao: coletando dados ('+s.n+'/5 horas)';return;}
 var c=s.acc>=85?'#43a047':s.acc>=70?'#9ccc65':s.acc>=50?'#ef6c00':'#ef5350';
 var q=s.acc>=85?'Excelente':s.acc>=70?'Boa':s.acc>=50?'Regular':'Fraca';
 e.innerHTML='🎯 Precisao: <b style="color:'+c+'">'+s.acc.toFixed(0)+'% ('+q+')</b>';
}
function aPS(){var x=new XMLHttpRequest();
 x.onreadystatechange=function(){if(x.readyState==4&&x.status==200){try{atualizarPS(JSON.parse(x.responseText));}catch(e){}}};
 x.open('GET','/prevstat',true);x.send();}
setInterval(aPS,30000);aPS();
</script>)JS"));

    // Inversor unico
    server.sendContent(F("<h3>⚡ Inversor</h3>"
         "<div id='card_baixa' class='cg'><div class='cr'>"
         "<span class='cn'>⚡ Sempre ligado (monitorado)</span><span id='st_baixa' class='cs'>--</span></div>"
         "<div id='sub_baixa' class='ci'>--</div></div>"));

    // Sinal AC
    server.sendContent(F("<h3>📶 Sinal AC do Inversor</h3>"
         "<div class='sig-box'><div class='cr'>"
         "<span class='sig-lbl'>GPIO35 — AC Inversor</span>"
         "<span id='ac_baixa_txt' class='sig-val' style='font-size:14px'>--</span></div>"
         "<div id='ac_baixa_sub' class='sig-sub'>--</div>"
         "<div class='bb'><div id='ac_baixa_bv' class='bv' style='width:0%'></div></div></div>"));

    // Previsão solar
    if (cfgPrevisao.ativa && cfgPrevisao.configurada) {
        server.sendContent(F("<div id='prev_box' class='pd' style='display:none'>"
             "<div class='dt'>☀️ Previsao Solar</div>"
             "<div class='grid2'>"
             "<div style='text-align:center'><div style='font-size:10px;color:#546e7a'>Esta hora</div>"
             "<div id='prev_h' class='dv'>--</div></div>"
             "<div style='text-align:center'><div style='font-size:10px;color:#546e7a'>Restante hoje</div>"
             "<div id='prev_r' class='dv'>--</div></div></div>"
             "<div id='prev_acc' class='ds' style='margin-top:6px;font-size:11px'>🎯 Precisao: --</div>"
             "<div class='ds'><a href='/previsao' style='color:#43a047'>Ver completo</a></div></div>"));
    }

    // SVG fluxo
    server.sendContent(F("<h3 style='text-align:center;margin:8px 0 6px'>⚡ Fluxo de Energia</h3>"
         "<svg viewBox='0 0 340 220' style='width:100%;height:auto;display:block'>"
         "<path id='ln_pb' d='M110,50 C160,20 200,20 240,50' fill='none' stroke='#333' stroke-width='3'/>"
         "<path id='ln_pc' d='M90,85 C80,125 90,145 130,168' fill='none' stroke='#333' stroke-width='3'/>"
         "<path id='ln_bc' d='M255,85 C260,125 250,145 210,168' fill='none' stroke='#333' stroke-width='3'/>"
         "<g><rect x='20' y='10' width='100' height='80' rx='12' fill='#181818' id='rect_p' stroke='#455a64' stroke-width='2'/>"
         "<text x='70' y='36' text-anchor='middle' font-size='20'>☀️</text>"
         "<text x='70' y='50' text-anchor='middle' font-size='9' fill='#78909c'>PAINEL</text>"
         "<text id='sv_ip' x='70' y='65' text-anchor='middle' font-size='13' fill='#455a64' font-weight='bold'>0.0A</text>"
         "<text id='sv_wp' x='70' y='80' text-anchor='middle' font-size='11' fill='#455a64'>0W</text></g>"
         "<g><rect x='220' y='10' width='100' height='80' rx='12' fill='#181818' id='rect_b' stroke='#455a64' stroke-width='2'/>"
         "<text id='sv_ico_b' x='270' y='34' text-anchor='middle' font-size='18'>🔋</text>"
         "<text x='270' y='48' text-anchor='middle' font-size='9' fill='#78909c'>BANCO</text>"
         "<text id='sv_soc' x='270' y='63' text-anchor='middle' font-size='13' fill='#455a64' font-weight='bold'>--%</text>"
         "<text id='sv_ib' x='270' y='78' text-anchor='middle' font-size='11' fill='#455a64'>--</text></g>"
         "<g><rect id='rect_c' x='105' y='163' width='130' height='55' rx='10' fill='#181818' stroke='#3a3a3a' stroke-width='2'/>"
         "<text x='130' y='195' font-size='18'>🏠</text>"
         "<text id='sv_ico_inv' x='145' y='175' text-anchor='start' font-size='9' fill='#78909c'>CASA</text>"
         "<text id='sv_ic' x='228' y='190' text-anchor='end' font-size='13' fill='#3a3a3a' font-weight='bold'>--</text>"
         "<text id='sv_wc' x='228' y='205' text-anchor='end' font-size='11' fill='#3a3a3a'>--</text></g>"
         "</svg>"));

    server.sendContent(F("<div class='grid3' style='gap:6px;margin:4px 0'>"
         "<div class='sc' style='padding:8px;text-align:center'><div class='lbl'>☀️ Painel</div>"
         "<div id='cc_p' style='font-size:14px;font-weight:bold'>--</div>"
         "<div id='cw_p' style='font-size:11px;color:#78909c'>--</div></div>"
         "<div class='sc' style='padding:8px;text-align:center'><div class='lbl'>🏠 Casa</div>"
         "<div id='cc_c' style='font-size:14px;font-weight:bold;color:#4fc3f7'>--</div>"
         "<div id='cw_c' style='font-size:11px;color:#78909c'>--</div></div>"
         "<div class='sc' style='padding:8px;text-align:center'><div class='lbl'>🔋 Banco</div>"
         "<div id='cc_b' style='font-size:14px;font-weight:bold'>--</div>"
         "<div id='cw_b' style='font-size:11px;color:#78909c'>--</div></div></div>"
         "<div id='sys_info' class='nf' style='font-size:10px'>Carregando...</div>"));

    // JavaScript principal
    server.sendContent(F(R"JS(<script>
function sT(id,t){var e=document.getElementById(id);if(e)e.innerHTML=t;}
function sBc(id,c){var e=document.getElementById(id);if(e)e.style.borderColor=c;}
function sAttr(id,a,v){var e=document.getElementById(id);if(e)e.setAttribute(a,v);}
function atualizarDash(d){
 sT('dh_txt','⏱️ '+d.data_hora+(d.ntp?' <span style="color:#43a047">•NTP</span>':''));
 sT('banco_badge',d.nS+'S'+d.nP+'P');sT('banco_total',(d.nS*d.nP)+' bat');
 var cSOC=d.soc>=50?'#43a047':d.soc>=25?'#ef6c00':'#c62828';
 sT('bms_soc','<span style="color:'+cSOC+'">'+d.soc.toFixed(0)+'</span>');
 var socBv=document.getElementById('soc_bv');
 if(socBv){socBv.style.width=Math.min(100,d.soc)+'%';socBv.style.background=cSOC;socBv.textContent=d.soc.toFixed(0)+'%';}
 sT('banco_v',d.v_banco.toFixed(1));
 var cIB=d.ib>0.2?'#43a047':d.ib<-0.2?'#ef6c00':'#fdd835';
 sT('banco_i','<span style="color:'+cIB+'">'+Math.abs(d.ib).toFixed(2)+'</span>');
 sT('bms_ciclos',d.ciclos);sT('banco_cap',d.cap_banco.toFixed(2)+' Ah');
 sT('banco_w',Math.round(Math.abs(d.wb))+'W');
 var dirStr=d.ib>0.2?'↑ Carregando '+d.ib.toFixed(2)+'A':d.ib<-0.2?'↓ Descarregando '+Math.abs(d.ib).toFixed(2)+'A':'↔ Parado';
 sT('banco_dir','<span style="color:'+cIB+'">'+dirStr+'</span>');
 var cBLE=d.bms_valido&&d.bms_t_seg<15?'#43a047':'#ef5350';
 sT('ble_status','BLE: <span style="color:'+cBLE+'">'+d.ble_str+'</span> | '+d.bms_t_seg+'s atras');
 var cBaixa=d.inva?'#fdd835':'#546e7a';
 sBc('card_baixa',cBaixa);
 sT('st_baixa','<span style="color:'+cBaixa+'">'+(d.inva?'• ON':'○ OFF')+'</span>');
 sT('sub_baixa',d.nome_baixa+' | '+d.tempo_baixa+'s | Ligou:'+d.lig_baixa+' | Falhas:'+d.fal_baixa+(d.cal>=1&&d.cal<=3?' | <span style="color:#fdd835">calibrando sensor</span>':''));
 var cAc=d.ac_baixa_ok?'#43a047':'#546e7a';
 sT('ac_baixa_txt','<span style="color:'+cAc+'">'+(d.ac_baixa_ok?'• OK':'○ SEM AC')+'</span>');
 sT('ac_baixa_sub',d.ac_baixa_mv.toFixed(0)+' mV');
 var bAc=document.getElementById('ac_baixa_bv');
 if(bAc){bAc.style.width=Math.min((d.ac_baixa_mv/3300)*100,100)+'%';bAc.style.background=cAc;}
 var pBox=document.getElementById('prev_box');
 if(pBox){if(d.prev_ok&&(d.ah_prev_h>0||d.ah_prev_r>0)){
  pBox.style.display='block';var vbp=d.v_banco>1?d.v_banco:12;
  sT('prev_h',d.ah_prev_h.toFixed(1)+' Ah · '+Math.round(d.ah_prev_h*vbp)+' W');
  sT('prev_r',d.ah_prev_r.toFixed(1)+' Ah · '+Math.round(d.ah_prev_r*vbp)+' Wh');
 }else pBox.style.display='none';}
 if(d.tempo_val){
  var hm=d.tempo_h+'h '+(d.tempo_m<10?'0':'')+d.tempo_m+'min';
  if(d.tempo_carg){sT('tempo_ico','↑ Carregando');sT('tempo_txt','<span style="color:#43a047">'+hm+'</span>');sT('tempo_sub','para completar 100% | faltam '+d.ah_falta.toFixed(1)+' Ah');}
  else{sT('tempo_ico','↓ Descarregando');sT('tempo_txt','<span style="color:#ef6c00">'+hm+'</span>');sT('tempo_sub','ate a reserva de '+d.reserva.toFixed(0)+'% | util: '+d.ah_disp.toFixed(1)+' Ah');}
 }else{
  sT('tempo_ico',d.prot?'⚠️ PROTECAO ATIVA':'↔ Autonomia');sT('tempo_txt','--');
  sT('tempo_sub',d.prot?'SOC abaixo da reserva: inversor e cargas externas desligados':'corrente baixa para estimar | util: '+d.ah_disp.toFixed(1)+' Ah');}
 if(d.prot){
  var falta=d.prot_libera-d.soc;if(falta<0)falta=0;
  var ahF=d.cap_banco*falta/100;
  var tx='<span style="color:#ef5350">Religa com SOC '+d.prot_libera.toFixed(0)+'%</span>';
  var sb='SOC atual '+d.soc.toFixed(0)+'% | faltam '+falta.toFixed(0)+'% (~'+ahF.toFixed(1)+' Ah)';
  if(d.ib>0.3&&ahF>0){var h2=ahF/d.ib,hi=Math.floor(h2),mi=Math.round((h2-hi)*60);sb+=' | previsao: '+(hi>0?hi+'h ':'')+mi+'min';}
  else if(d.ib<=0.3)sb+=' | bateria nao esta carregando';
  sb+='<br>Claridade volta com '+d.lim_clar.toFixed(0)+'% | Fonte com '+d.lim_fonte.toFixed(0)+'% | Jardim com '+d.lim_jard.toFixed(0)+'%';
  sT('tempo_ico','⚠️ PROTECAO ATIVA');sT('tempo_txt',tx);sT('tempo_sub',sb);}
 var painelGer=(d.ip>0.5),batCarg=(d.ib>0.2),batDesc=(d.ib<-0.2);
 var cP=painelGer?'#fdd835':'#455a64';
 var cBat=d.soc>=50?'#43a047':d.soc>=25?'#ef6c00':'#c62828';
 var cCas=d.inva?'#fdd835':'#3a3a3a';
 sAttr('rect_p','stroke',cP);sAttr('rect_b','stroke',cBat);sAttr('rect_c','stroke',cCas);
 sAttr('ln_pb','stroke',(painelGer&&batCarg)?'#43a047':'#333');
 sAttr('ln_pc','stroke',(painelGer&&d.ic>0.3)?'#fdd835':'#333');
 sAttr('ln_bc','stroke',(batDesc&&d.ic>0.3)?'#ef6c00':'#333');
 var e=document.getElementById('sv_ip');if(e){e.textContent=painelGer?d.ip.toFixed(1)+'A':'0.0A';e.style.fill=cP;}
 e=document.getElementById('sv_wp');if(e){e.textContent=painelGer?Math.round(d.wp)+'W':'0W';e.style.fill=cP;}
 sT('sv_ico_b',batCarg?'↑🔋':batDesc?'↓🔋':'🔋');
 e=document.getElementById('sv_soc');if(e){e.textContent=d.soc.toFixed(0)+'%';e.style.fill=cBat;}
 e=document.getElementById('sv_ib');if(e){e.textContent=(batCarg?'+':batDesc?'-':'~')+Math.abs(d.ib).toFixed(1)+'A';e.style.fill=cBat;}
 sT('sv_ico_inv',d.inva?'🏠⚡':'🏠●');
 e=document.getElementById('sv_ic');if(e){e.textContent=d.ic.toFixed(1)+'A';e.style.fill=cCas;}
 e=document.getElementById('sv_wc');if(e){e.textContent=Math.round(d.wc)+'W';e.style.fill=cCas;}
 var cB2=batCarg?'#43a047':batDesc?'#ef6c00':'#fdd835';
 sT('cc_p','<span style="color:'+cP+'">'+(painelGer?d.ip.toFixed(1)+'A':'0.0A')+'</span>');
 sT('cw_p',painelGer?Math.round(d.wp)+'W':'0W');
 sT('cc_c',d.ic.toFixed(1)+'A');sT('cw_c',Math.round(d.wc)+'W');
 sT('cc_b','<span style="color:'+cB2+'">'+(batCarg?'+':batDesc?'-':'~')+Math.abs(d.ib).toFixed(1)+'A</span>');
 sT('cw_b',Math.round(Math.abs(d.wb))+'W');
 var si='📶 '+d.ram.toFixed(1)+'KB RAM | Up '+d.uptime+'s | Cap '+d.cap_banco.toFixed(1)+'Ah';
 if(d.modo_teste)si+=' | <span style="color:#ef6c00">MODO TESTE</span>';
 sT('sys_info',si);
 var ind=document.getElementById('upd_ind');
 if(ind){ind.style.opacity='1';setTimeout(function(){if(ind)ind.style.opacity='0.3';},300);}}
function aD(){var x=new XMLHttpRequest();
 x.onreadystatechange=function(){if(x.readyState==4&&x.status==200){try{atualizarDash(JSON.parse(x.responseText));}catch(e){}}};
 x.open('GET','/dados',true);x.send();}
setInterval(aD,2000);aD();
</script>)JS"));

    paginaFim(true);
}

// ── Card "Iluminação e Fonte" do dashboard ──
void enviarCardIluminacao() {
    server.sendContent(F("<div class='pd' style='margin:6px 0;border-color:#fdd835;background:#1a1700'>"
        "<div class='dt' style='color:#fdd835'>💡 Iluminacao e Fonte</div>"
        "<div id='il_0' class='ds' style='font-size:12px;line-height:1.7;color:#e0e0e0'>--</div>"
        "<div id='il_1' class='ds' style='font-size:12px;line-height:1.7;color:#e0e0e0'>--</div>"
        "<div id='il_2' class='ds' style='font-size:12px;line-height:1.7;color:#e0e0e0'>--</div>"
        "<div id='il_tot' class='ds' style='font-size:11px;margin-top:4px'></div>"
        "<div id='il_cal' class='ds' style='font-size:11px;color:#fdd835'></div></div>"));
    server.sendContent(F(R"JS(<script>
function ilR(){var x=new XMLHttpRequest();
 x.onreadystatechange=function(){if(x.readyState==4&&x.status==200){try{
  var d=JSON.parse(x.responseText),nm=['Claridade','Jardim','Fonte'],ic=['💡','🌿','⛲'];
  for(var k=0;k<3;k++){var h;
   if(!d.on[k])h='<span style="color:#546e7a">○ desativada</span>';
   else if(d.rele[k])h='<span style="color:#fdd835">● LIGADA</span>'+(d.a[k]>0?' · '+d.a[k].toFixed(2)+' A (~'+Math.round(d.w[k])+' W)':'');
   else h='<span style="color:#78909c">○ desligada</span> <span style="font-size:10px;color:#546e7a">('+d.mot[k]+')</span>';
   document.getElementById('il_'+k).innerHTML=ic[k]+' <b>'+nm[k]+'</b>: '+h;}
  document.getElementById('il_tot').innerHTML=d.tot_a>0?'Consumo agora: <b>'+d.tot_a.toFixed(2)+' A</b> (~'+Math.round(d.tot_a*d.vb)+' W)':'';
  document.getElementById('il_cal').innerHTML=d.cal_ativo?'🔬 Medindo o consumo ('+nm[d.cal_k]+')...':'';
 }catch(e){}}};
 x.open('GET','/iluminacao',true);x.send();}
setInterval(ilR,3000);ilR();
</script>)JS"));
}

// ═══ BLOCO 35 — BMS BLUETOOTH (página) ═══
void handleBMSScan() {
    if (!logado) { server.send(403); return; }
    if (!bleScanAtivo) bleScanSolicitado = true;
    server.send(200, "application/json", "{\"ok\":true}");
}

void handleBMSLista() {
    if (!logado) { server.send(403); return; }
    String j = "{\"scan\":";
    j += (bleScanAtivo || bleScanSolicitado) ? "true" : "false";
    j += ",\"itens\":[";
    uint8_t n = bleListaN;
    for (uint8_t i = 0; i < n; i++) {
        if (i) j += ",";
        j += "{\"mac\":\""; j += bleLista[i].mac; j += "\",\"nome\":\"";
        for (const char* p = bleLista[i].nome; *p; p++) {
            char ch = *p;
            if (ch == '"' || ch == '\\' || (unsigned char)ch < 32 || (unsigned char)ch > 126) ch = ' ';
            j += ch;
        }
        j += "\",\"rssi\":"; j += String(bleLista[i].rssi);
        j += ",\"jbd\":";    j += bleLista[i].jbd ? "true" : "false";
        j += "}";
    }
    j += "]}";
    server.send(200, "application/json", j);
}

void handleBMS() {
    if (!logado) { server.sendHeader("Location","/login"); server.send(302); return; }
    String msg = "";

    if (server.method() == HTTP_POST) {
        String acao = server.arg("acao");
        if (acao == "salvar_mac") {
            String mac = server.arg("mac");
            if (!macValido(mac)) {
                msg = "<div class='er'>✗ MAC invalido. Formato: AA:BB:CC:DD:EE:FF</div>";
            } else {
                aplicarMacBMS(mac);
                msg = "<div class='ok'>✓ BMS salva (" + mac + "). Conectando...</div>";
            }
        } else if (acao == "reconectar") {
            desconectarBMS();
            bleManualOff = false;
            ctrlBLE.tUltimoTentativa = 0;
            ctrlBLE.falhasConsec     = 0;
            msg = "<div class='ok'>✓ Conectando a BMS...</div>";
            adicionarLog("BMS: conexao manual");
        } else if (acao == "desconectar") {
            bleManualOff = true;
            desconectarBMS();
            msg = "<div class='ok'>✓ BMS desconectada. Nao reconecta sozinha.</div>";
            adicionarLog("BMS: desconexao manual");
        } else if (acao == "limpar") {
            bleManualOff = false;
            desconectarBMS();
            cfgBMS.configurada   = false;
            cfgBMS.macAddress[0] = '\0';
            dadosBMS.valido      = false;
            salvarConfigBMS();
            msg = "<div class='ok'>✓ BMS removida.</div>";
            adicionarLog("BMS: config removida");
        }
    }

    paginaInicio("RRFS Energia - BMS");
    String c = msg;
    c += F("<div class='nf'>📡 <b>BMS Bluetooth JBD/LanmaoBMS</b><br>"
           "1) Feche o app LanmaoBMS no celular.<br>"
           "2) Toque em <b>Buscar BMS</b> e escolha a sua.<br>"
           "3) Banco e reserva: pagina <a href='/bateria' style='color:#90caf9'>Bateria</a>.</div>"
           "<h3>⚙️ BMS selecionada</h3>");
    if (cfgBMS.configurada) {
        char macBuf[96];
        snprintf(macBuf, sizeof(macBuf),
            "<div class='ok' style='font-family:monospace;letter-spacing:2px'>✓ <b>%s</b></div>", cfgBMS.macAddress);
        c += macBuf;
    } else {
        c += F("<div class='wn'>⚠️ Nenhuma BMS selecionada</div>");
    }
    c += F("<button type='button' class='btn-b' id='btnScan' onclick='iniciarScan()'>🔍 Buscar BMS</button>"
           "<div id='scan_st' style='text-align:center;font-size:11px;color:#78909c;margin:6px 0'></div>"
           "<div id='scan_lista'></div>"
           "<details style='margin-top:8px'><summary style='font-size:12px;color:#78909c'>"
           "Informar MAC manualmente</summary>"
           "<form method='POST' action='/bms'>"
           "<input type='hidden' name='acao' value='salvar_mac'>"
           "<label>MAC (AA:BB:CC:DD:EE:FF):</label>"
           "<input type='text' name='mac' maxlength='17' placeholder='AA:BB:CC:DD:EE:FF' "
           "style='font-family:monospace;text-transform:uppercase' required>"
           "<button type='submit' class='btn-b btn-sm'>💾 Salvar MAC</button></form></details>");
    server.sendContent(c);
    enviarScriptScanBMS("/bms");

    c = F("<h3>📊 Status BLE</h3>"
           "<div class='bms-card'>"
           "<div class='grid2'>"
           "<div><div style='font-size:10px;color:#7b1fa2'>Estado BLE</div>"
           "<div id='b_estado' class='bms-val' style='font-size:16px'>--</div></div>"
           "<div><div style='font-size:10px;color:#7b1fa2'>Falhas</div>"
           "<div id='b_falhas' class='bms-val' style='font-size:16px'>--</div></div></div>"
           "<div class='grid3' style='margin-top:8px'>"
           "<div style='text-align:center'><div style='font-size:9px;color:#7b1fa2'>Corrente</div>"
           "<div id='b_corr' class='bms-val'>--</div><div id='b_dir' class='bms-sub'>--</div></div>"
           "<div style='text-align:center'><div style='font-size:9px;color:#7b1fa2'>Tensao</div>"
           "<div id='b_tensao' class='bms-val'>--</div><div class='bms-sub'>V/bat</div></div>"
           "<div style='text-align:center'><div style='font-size:9px;color:#7b1fa2'>Capacidade</div>"
           "<div id='b_cap' class='bms-val'>--</div><div class='bms-sub'>Ah</div></div></div>"
           "<div class='grid3' style='margin-top:6px'>"
           "<div style='text-align:center'><div style='font-size:9px;color:#7b1fa2'>SOC</div>"
           "<div id='b_soc' class='bms-val'>--</div><div class='bms-sub'>%</div></div>"
           "<div style='text-align:center'><div style='font-size:9px;color:#7b1fa2'>Ciclos</div>"
           "<div id='b_ciclos' class='bms-val'>--</div><div class='bms-sub'>BMS</div></div>"
           "<div style='text-align:center'><div style='font-size:9px;color:#7b1fa2'>Ultima</div>"
           "<div id='b_ultima' class='bms-val' style='font-size:14px'>--</div>"
           "<div class='bms-sub'>seg atras</div></div></div></div>"
           "<h3>⚙️ Acoes da BMS</h3>"
           "<form method='POST' action='/bms'><input type='hidden' name='acao' value='reconectar'>"
           "<button type='submit' class='btn-g btn-sm'>▶ Conectar / Reconectar</button></form>"
           "<form method='POST' action='/bms' style='margin-top:6px'>"
           "<input type='hidden' name='acao' value='desconectar'>"
           "<button type='submit' class='btn-o btn-sm'>⏹ Desconectar</button></form>"
           "<form method='POST' action='/bms' style='margin-top:6px' onsubmit='return confirm(\"Remover BMS?\")'>"
           "<input type='hidden' name='acao' value='limpar'>"
           "<button type='submit' class='btn-r btn-sm'>🗑 Remover BMS</button></form>"
           "<form method='GET' action='/config'>"
           "<button type='submit' class='btn-s btn-sm' style='margin-top:6px'>← Voltar</button></form>"
           "<script>"
           "function sT(id,t){var e=document.getElementById(id);if(e)e.innerHTML=t;}"
           "function atualizarBMS(d){"
           "var cBLE=d.bms_valido&&d.bms_t_seg<15?'#a5d6a7':'#ef9a9a';"
           "sT('b_estado','<span style=\"color:'+cBLE+'\">'+d.ble_str+'</span>');"
           "sT('b_falhas','<span style=\"color:'+(d.ble_falhas>3?'#ef5350':'#a5d6a7')+'\">'+d.ble_falhas+'</span>');"
           "var cI=d.bms_corr>0.2?'#43a047':d.bms_corr<-0.2?'#ef6c00':'#fdd835';"
           "sT('b_corr','<span style=\"color:'+cI+'\">'+Math.abs(d.bms_corr).toFixed(2)+'A</span>');"
           "var dS=d.bms_corr>0.2?'↑ Carg':d.bms_corr<-0.2?'↓ Desc':'↔ Parado';"
           "sT('b_dir','<span style=\"color:'+cI+'\">'+dS+'</span>');"
           "sT('b_tensao',d.bms_tensao.toFixed(2));sT('b_cap',d.bms_cap.toFixed(2));"
           "var cS=d.bms_soc>=50?'#43a047':d.bms_soc>=25?'#ef6c00':'#c62828';"
           "sT('b_soc','<span style=\"color:'+cS+'\">'+d.bms_soc.toFixed(0)+'</span>');"
           "sT('b_ciclos',d.bms_ciclos);sT('b_ultima',d.bms_t_seg);}"
           "function aD(){var x=new XMLHttpRequest();"
           "x.onreadystatechange=function(){if(x.readyState==4&&x.status==200){"
           "try{atualizarBMS(JSON.parse(x.responseText));}catch(e){}}};"
           "x.open('GET','/dados',true);x.send();}"
           "setInterval(aD,3000);aD();</script>");
    server.sendContent(c);
    paginaFim(true);
}

// ═══ BLOCO 36 — BATERIA (banco + proteção) ═══
void handleBateria() {
    if (!logado) { server.sendHeader("Location","/login"); server.send(302); return; }
    String msg = "";

    if (server.method() == HTTP_POST) {
        String acao = server.arg("acao");
        if (acao == "config_banco") {
            if (!aplicarFormBanco()) msg = "<div class='er'>Modo invalido (1-4)</div>";
            else {
                char msgBuf[110];
                snprintf(msgBuf, sizeof(msgBuf), "✓ Banco salvo: Modo%d | %dS%dP (%d baterias)",
                         banco.modo, banco.nS, banco.nP, banco.nS * banco.nP);
                msg = "<div class='ok'>" + String(msgBuf) + "</div>";
            }
        } else if (acao == "protecao") {
            String s = server.arg("reserva");
            s.trim(); s.replace(',', '.');
            float r = s.toFloat();
            if (s.length() == 0 || r < 0.0f || r > 50.0f) {
                msg = "<div class='er'>Reserva: 0 a 50%</div>";
            } else {
                protecao.reservaPct = r;
                salvarConfigProtecao();
                atualizarProtecao();
                snprintf(tempBuf, sizeof(tempBuf), "Reserva bateria: %.0f%%", r);
                adicionarLog(tempBuf);
                msg = "<div class='ok'>✓ Reserva salva: " + String((int)r) + "%</div>";
            }
        }
    }

    paginaInicio("RRFS Energia - Bateria");
    String c = msg;
    EstimativaTempo est = calcularTempoRestante();

    const char* modoNome = "";
    if (banco.modo == 1) modoNome = "UNICO";
    else if (banco.modo == 2) modoNome = "PARALELO";
    else if (banco.modo == 3) modoNome = "SERIE";
    else if (banco.modo == 4) modoNome = "SERIE+PARALELO";

    c += F("<h3>🔋 Status Atual do Banco</h3><div class='banco-card'>");
    addf(c, "<div class='banco-title'>Modo %d: %s | %dS%dP (%d baterias)</div>",
         banco.modo, modoNome, banco.nS, banco.nP, banco.nS * banco.nP);
    addf(c,
         "<div class='grid4' style='margin-top:8px'>"
         "<div style='text-align:center'><div style='font-size:9px;color:#7b1fa2'>Tensao</div>"
         "<div style='font-size:16px;font-weight:bold;color:#4fc3f7'>%.2fV</div></div>"
         "<div style='text-align:center'><div style='font-size:9px;color:#546e7a'>Corrente</div>"
         "<div style='font-size:16px;font-weight:bold;color:#43a047'>%.2fA</div></div>"
         "<div style='text-align:center'><div style='font-size:9px;color:#546e7a'>Capacidade</div>"
         "<div style='font-size:16px;font-weight:bold;color:#fdd835'>%.0fAh</div></div>"
         "<div style='text-align:center'><div style='font-size:9px;color:#90a4ae'>Potencia</div>"
         "<div style='font-size:16px;font-weight:bold;color:#ce93d8'>%.0fW</div></div></div></div>",
         dadosBanco.tensaoTotal, dadosBanco.correnteTotal,
         dadosBanco.capacidadeTotal, dadosBanco.potencia);
    server.sendContent(c);
    c = "";

    c += F("<h3>⚡ Protecao da Bateria</h3>");
    if (protecao.ativa)
        c += F("<div class='al'>⚠️ PROTECAO ATIVA: SOC abaixo da reserva. "
               "Inversor, iluminacao e fonte desligados.</div>");

    addf(c,
         "<div class='nf' style='font-size:11px'>Ao chegar na reserva o sistema desliga o "
         "<b>Inversor</b> e as <b>cargas externas</b>. Religa quando o SOC passar de "
         "<b>%.0f%%</b> (reserva + %.0f%%).</div>",
         protecao.reservaPct + PROT_HISTERESE_PCT, PROT_HISTERESE_PCT);

    if (bmsFresca()) {
        addf(c,
             "<div class='sc' style='text-align:center'>"
             "<div class='lbl'>Energia utilizavel ate a reserva</div>"
             "<div class='val' style='color:#4fc3f7'>%.1f Ah</div>"
             "<div class='sub'>SOC %.0f%% | reserva %.0f%% | banco %.0f Ah</div></div>",
             est.ahDisp, dadosBMS.soc, protecao.reservaPct, dadosBanco.capacidadeTotal);
    } else {
        c += F("<div class='wn' style='font-size:11px'>BMS sem dados: protecao inativa.</div>");
    }

    c += F("<form method='POST' action='/bateria'>"
           "<input type='hidden' name='acao' value='protecao'>"
           "<label>Reserva de protecao (% da bateria que nao sera usada):</label>");
    addf(c, "<input type='number' name='reserva' min='0' max='50' step='1' required value='%.0f'>",
         protecao.reservaPct);
    c += F("<button type='submit' class='btn-g'>💾 Salvar Reserva</button></form>"
           "<h3>⚙️ Configurar Banco</h3>");
    server.sendContent(c);
    c = "";

    campoBanco(c, "/bateria");
    c += F("<button type='submit' class='btn-g' style='margin-top:16px'>💾 Salvar Configuracao</button></form>");
    server.sendContent(c);
    c = "";

    bool bmsOK = bmsFresca() && (millis() - dadosBMS.tUltimaDado < 15000UL);
    c += F("<h3>📡 BMS Unitaria (Dados Brutos)</h3>");
    addf(c,
         "<div class='bms-card'><div class='grid3'>"
         "<div style='text-align:center'><div style='font-size:9px;color:#7b1fa2'>Corrente</div><div class='bms-val'>%.2fA</div></div>"
         "<div style='text-align:center'><div style='font-size:9px;color:#7b1fa2'>Tensao</div><div class='bms-val'>%.2fV</div></div>"
         "<div style='text-align:center'><div style='font-size:9px;color:#7b1fa2'>Capacidade</div><div class='bms-val'>%.0fAh</div></div>"
         "</div>",
         dadosBMS.corrente, dadosBMS.tensao, dadosBMS.capacidadeAh);
    addf(c,
         "<div class='grid3' style='margin-top:6px'>"
         "<div style='text-align:center'><div style='font-size:9px;color:#7b1fa2'>SOC</div><div class='bms-val'>%.0f%%</div></div>"
         "<div style='text-align:center'><div style='font-size:9px;color:#7b1fa2'>Ciclos</div><div class='bms-val'>%d</div></div>"
         "<div style='text-align:center'><div style='font-size:9px;color:#7b1fa2'>BLE</div>"
         "<div class='bms-val' style='color:%s'>%s</div></div></div></div>",
         dadosBMS.soc, (int)dadosBMS.ciclos,
         bmsOK ? "#a5d6a7" : "#ef9a9a", bmsOK ? "OK" : "OFF");
    c += FPSTR(JS_MOSTRAR_CAMPOS);
    server.sendContent(c);
    paginaFim(true);
}

// ═══ BLOCO 37 — CONTROLE ═══
static void addFormLimiar(String& c, const char* titulo, const char* nota,
                          const char* acao, int valor, const char* label, const char* hint) {
    c += "<h3>"; c += titulo; c += "</h3>";
    if (nota && nota[0]) { c += "<div class='nf' style='font-size:11px'>"; c += nota; c += "</div>"; }
    c += "<form method='POST' action='/controle'><input type='hidden' name='acao' value='";
    c += acao; c += "'><label>"; c += label; c += "</label>";
    addf(c, "<input type='number' name='%s' min='50' max='2000' step='10' required value='%d'>", acao, valor);
    c += "<div class='nf' style='font-size:11px'>"; c += hint; c += "</div>";
    c += F("<button type='submit' class='btn-g'>💾 Salvar</button></form>");
}

static bool salvarLimiarSinalForm(const char* campo, int& destino, const char* logmsg, String& msg) {
    int lim = server.arg(campo).toInt();
    if (lim < 50 || lim > 2000) { msg = "<div class='er'>Limiar 50-2000mV</div>"; return false; }
    destino = lim;
    salvarLimiaresSinal();
    adicionarLog(logmsg);
    msg = "<div class='ok'>✓ Limiar salvo!</div>";
    return true;
}

void handleControle() {
    if (!logado) { server.sendHeader("Location", "/login"); server.send(302); return; }
    String msg = "";

    if (server.method() == HTTP_POST) {
        String acao = server.arg("acao");
        auto exigeTeste = [&]() -> bool {
            if (!modoTeste) { msg = "<div class='er'>Ative o teste!</div>"; return false; }
            return true;
        };
        if (ilumProcessarAcao(acao, msg)) {
            // tratado
        } else if (acao == "lim_lamp") {
            float ll = server.arg("lim_lamp").toFloat();
            if (ll < 0 || ll > 89) msg = "<div class='er'>SOC: 0-89%</div>";
            else { limiares.pctLampExt = ll; salvarLimiares(); adicionarLog("Limiar lamp salvo"); msg = "<div class='ok'>✓ Salvo!</div>"; }
        } else if (acao == "reles") {
            aplicarFormReles();
            msg = "<div class='ok'>✓ Inversao salva!</div>";
        } else if (acao == "lim_ac") {
            salvarLimiarSinalForm("lim_ac", limiarSinal.limiarAcMV, "Limiar AC salvo", msg);
        } else if (acao == "entrar_teste") {
            if (calibAtiva()) msg = "<div class='er'>Calibracao em andamento</div>";
            else {
                modoTeste = true; tInicioTeste = millis(); TIMEOUT_TESTE_MS = 60000UL;
                adicionarLog("Modo teste ATIVO"); msg = "<div class='ok'>✓ Modo teste ativo 60s!</div>";
            }
        } else if (acao == "sair_teste") {
            modoTeste = false; TIMEOUT_TESTE_MS = 30000UL; reTesteK = -1;
            desligarInvBaixa(); desligarLampExt(); desligarLampJardim(); desligarFonte();
            maqBaixa.estado = INV_A_DESLIGADO; maqBaixa.tInicioEstado = millis();
            adicionarLog("Modo teste encerrado"); msg = "<div class='ok'>✓ Teste encerrado!</div>";
        } else if (acao == "teste_rele") {
            if (exigeTeste()) {
                int k = server.arg("k").toInt();
                if (k >= 0 && k <= 3) { releSetK(k, server.arg("on") == "1"); msg = "<div class='ok'>Rele atualizado</div>"; }
            }
        }
    }
    verificarTimeoutTeste();

    paginaInicio("RRFS Energia - Controle");
    String c = msg;
    c += F("<div class='nf' style='font-size:11px'>⚡ <b>Controle v2.0</b> — inversor unico (sempre ligado, monitorado) + iluminacao + fonte</div>"
           "<h3>📊 Status ao Vivo</h3>"
           "<div id='ctrl_card_baixa' class='cg'><div class='cr'><span class='cn'>⚡ Inversor</span>"
           "<span id='ctrl_st_baixa' class='cs'>--</span></div><div id='ctrl_sub_baixa' class='ci'>--</div></div>"
           "<div class='sc' style='margin-top:6px'><div class='lbl'>🔋 SOC Banco (BMS)</div>"
           "<div class='bb'><div id='ctrl_soc_bv' class='bv' style='width:0%'>0%</div></div>"
           "<div id='ctrl_soc_info' style='font-size:11px;color:#546e7a;text-align:center'>Aguardando BMS...</div></div>"
           "<h3>⚙️ Limiar de SOC das Cargas Externas</h3>"
           "<div class='nf' style='font-size:11px'>SOC% minimo para a <b>claridade</b>. A fonte corta com +5% e o jardim com +10%.</div>"
           "<form method='POST' action='/controle'><input type='hidden' name='acao' value='lim_lamp'>"
           "<label>SOC% minimo:</label>");
    addf(c, "<input type='number' name='lim_lamp' min='0' max='89' step='1' required value='%.0f'>", limiares.pctLampExt);
    c += F("<button type='submit' class='btn-g'>💾 Salvar Limiar</button></form>");
    server.sendContent(c); c = "";

    char hBuf[100];
    snprintf(hBuf, sizeof(hBuf), "Liga >%dmV | Desliga <%dmV | Confirma em 400ms",
             limiarSinal.limiarAcMV + AC_HISTERESE_LIGA_MV, limiarSinal.limiarAcMV - AC_HISTERESE_DESLIGA_MV);
    addFormLimiar(c, "📶 Limiar Sinal AC do Inversor (GPIO35)", "", "lim_ac", limiarSinal.limiarAcMV, "Limiar AC (mV):", hBuf);
    server.sendContent(c); c = "";

    ilumHtmlControle(c);
    server.sendContent(c); c = "";

    c += F("<h3>🔄 Reles (inversao + teste)</h3>");
    htmlReles(c, "/controle", false);
    server.sendContent(c); c = "";

    c += F("<h3>🧪 Modo Teste (60s)</h3>");
    if (modoTeste) {
        unsigned long tr = (millis() - tInicioTeste >= TIMEOUT_TESTE_MS) ? 0 : (TIMEOUT_TESTE_MS - (millis() - tInicioTeste)) / 1000UL;
        addf(c, "<div class='al'>⚠️ MODO TESTE — Timeout em %lus</div>", tr);
        c += F("<form method='POST' action='/controle'><input type='hidden' name='acao' value='sair_teste'>"
               "<button type='submit' class='btn-r'>⏹ Sair do Teste</button></form>");
        static const char* const NM[4] = {"⚡ Inversor", "💡 Claridade", "🌿 Jardim", "⛲ Fonte"};
        bool on[4] = {estados.invBaixa, estados.lampExt, estados.lampJardim, estados.fonte};
        for (int k = 0; k < 4; k++) {
            const char* cor = on[k] ? "#43a047" : "#546e7a";
            addf(c, "<div class='cg' style='border-color:%s;margin-top:8px'><div class='cr'><span class='cn'>%s</span>"
                    "<span class='cs' style='color:%s'>%s</span></div><div class='grid2' style='gap:6px;margin-top:8px'>",
                 cor, NM[k], cor, on[k] ? "ON" : "OFF");
            addf(c, "<form method='POST' action='/controle' style='margin:0'><input type='hidden' name='acao' value='teste_rele'>"
                    "<input type='hidden' name='k' value='%d'><input type='hidden' name='on' value='1'>"
                    "<button type='submit' class='btn-g btn-sm'>↑ LIGAR</button></form>"
                    "<form method='POST' action='/controle' style='margin:0'><input type='hidden' name='acao' value='teste_rele'>"
                    "<input type='hidden' name='k' value='%d'><input type='hidden' name='on' value='0'>"
                    "<button type='submit' class='btn-r btn-sm'>↓ DESLIGAR</button></form></div></div>", k, k);
        }
    } else {
        c += F("<div class='nf' style='font-size:11px'>⚠️ O monitor automatico fica suspenso durante o teste.</div>"
               "<form method='POST' action='/controle'><input type='hidden' name='acao' value='entrar_teste'>"
               "<button type='submit' class='btn-o'>▶ Ativar Modo Teste (60s)</button></form>");
    }
    c += F(R"JS(<script>
function sT(id,t){var e=document.getElementById(id);if(e)e.innerHTML=t;}
function atualizarCtrl(d){
 var c=d.inva?'#fdd835':'#546e7a';
 var e=document.getElementById('ctrl_card_baixa');if(e)e.style.borderColor=c;
 sT('ctrl_st_baixa','<span style="color:'+c+'">'+(d.inva?'• ON':'○ OFF')+'</span>');
 sT('ctrl_sub_baixa',d.nome_baixa+' | '+d.tempo_baixa+'s | Ligou:'+d.lig_baixa+' | Falhas:'+d.fal_baixa+' | AC '+(d.ac_baixa_ok?'OK':'ausente'));
 var s=d.soc,cor=s>=50?'#2e7d32':s>=25?'#ef6c00':'#c62828',bv=document.getElementById('ctrl_soc_bv');
 if(bv){bv.style.width=Math.min(100,s)+'%';bv.style.background=cor;bv.textContent=Math.round(s)+'%';}
 sT('ctrl_soc_info',d.bms_valido?'SOC: '+s.toFixed(0)+'% | Ciclos: '+d.ciclos:'BMS desconectada');}
function aD(){var x=new XMLHttpRequest();
 x.onreadystatechange=function(){if(x.readyState==4&&x.status==200){try{atualizarCtrl(JSON.parse(x.responseText));}catch(e){}}};
 x.open('GET','/dados',true);x.send();}
setInterval(aD,2000);aD();
</script>)JS");
    server.sendContent(c);
    paginaFim(true);
}

// ═══ BLOCO 37B — CARGAS EXTERNAS: ações, seção da página Controle e API /iluminacao ═══
bool ilumProcessarAcao(const String& acao, String& msg) {
    if (acao.startsWith("ilum_toggle_")) {
        char ch = acao.charAt(12);
        int k = (ch == 'c') ? 0 : (ch == 'j') ? 1 : (ch == 'f') ? 2 : -1;
        if (k < 0) return true;
        bool novo = !ilumAtiva(k);
        if (k == 0) ilumCfg.claridade = novo; else if (k == 1) ilumCfg.jardim = novo; else ilumCfg.fonte = novo;
        salvarConfigIlum();
        if (!novo && ilumRelayOn(k)) ilumRele(k, false);
        ultimoLampCheck = 0;
        snprintf(tempBuf, sizeof(tempBuf), "Ilum %s %s", ILUM_NOME[k], novo ? "ATIVADA" : "DESATIVADA");
        adicionarLog(tempBuf);
        msg = String("<div class='ok'>✓ ") + ILUM_NOME[k] + (novo ? " ativada" : " desativada") + "</div>";
        return true;
    }
    if (acao == "ilum_hc") {
        String v = server.arg("hc");                       // "HH:MM"
        int p = v.indexOf(':');
        int h = (p > 0) ? v.substring(0, p).toInt() : -1;
        int m = (p > 0) ? v.substring(p + 1).toInt() : -1;
        int total = h * 60 + m;
        if (h < 0 || h > 23 || m < 0 || m > 59 || (total > 8 * 60 && total < 20 * 60))
            msg = "<div class='er'>Hora da claridade: 20:00 a 23:59 ou 00:00 a 08:00</div>";
        else {
            ilumCfg.clarDesligaMin = (uint16_t)total; salvarConfigIlum(); ultimoLampCheck = 0;
            msg = "<div class='ok'>✓ Horario da claridade salvo</div>";
        }
        return true;
    }
    if (acao == "ilum_jh") {
        int h = server.arg("jh").toInt();
        if (h > 23 || h < 0 || (h >= 9 && h <= LAMP_JARD_HORA_LIGA)) msg = "<div class='er'>Hora do jardim: 20 a 23 ou 0 a 8</div>";
        else { ilumCfg.jardDesligaH = (uint8_t)h; salvarConfigIlum(); ultimoLampCheck = 0; msg = "<div class='ok'>✓ Horario do jardim salvo</div>"; }
        return true;
    }
    if (acao == "ilum_cal") {
        int n = 0;
        for (int k = 0; k < ILUM_N; k++) if (ilumAtiva(k)) { ilum.forcar[k] = true; ilum.tRetry[k] = 0; n++; }
        ilum.tProx = 0; ultimoLampCheck = 0;
        adicionarLog("Ilum: medicao pedida pelo usuario");
        msg = n ? "<div class='ok'>✓ Medicao agendada (corrente estavel)</div>" : "<div class='er'>Ative um sistema primeiro</div>";
        return true;
    }
    return false;
}

void ilumHtmlControle(String& c) {
    float vB = (dadosBanco.tensaoTotal > 1.0f) ? dadosBanco.tensaoTotal : 12.0f;
    static const char* const TIT[3]  = {"💡 CLARIDADE", "🌿 JARDIM", "⛲ FONTE / AQUARIO"};
    static const char* const DESC[3] = {
        "Claridade/seguranca (GPIO33). Liga a noite no horario abaixo. E a ULTIMA a ser desligada pelo planejador.",
        "Jardinagem/decorativa (GPIO32). Liga a noite no horario abaixo. E a PRIMEIRA a ser desligada quando a energia ficar curta.",
        "Fonte com bombas d'agua (GPIO27). Fica ligada 24 h; so e desligada se a energia ficar curta (depois do jardim, antes da claridade)."};
        static const char* const ACAO[3] = {"ilum_toggle_c", "ilum_toggle_j", "ilum_toggle_f"};
        c += F("<h3>💡 Iluminacao e Fonte</h3><div class='nf' style='font-size:11px;line-height:1.6'>Ative so o que existe na casa. "
        "Ao ligar, o sistema mede sozinho o consumo de cada um (em A, com a corrente estavel) e repete a cada 7 dias. "
        "Com isso, a previsao solar e os padroes, decide o que desligar so quando necessario.</div>");
        for (int k = 0; k < ILUM_N; k++) {
            bool on = ilumAtiva(k);
            c += "<div class='cg' style='border-color:"; c += on ? "#fdd835" : "#546e7a"; c += "'><div class='cr'><span class='cn'><b>";
            c += TIT[k]; c += "</b></span><span class='cs' style='color:"; c += on ? "#fdd835" : "#546e7a"; c += "'>";
            c += on ? "ATIVADA" : "DESATIVADA"; c += "</span></div><div class='ci'>"; c += DESC[k]; c += "</div>";
            c += "<div id='ilx"; c += String(k); c += "' class='ci'>--</div><form method='POST' action='/controle'>"
            "<input type='hidden' name='acao' value='"; c += ACAO[k]; c += "'><button type='submit' class='";
            c += on ? "btn-r" : "btn-g"; c += " btn-sm'>"; c += on ? "⏹ Desativar" : "▶ Ativar"; c += "</button></form></div>";
        }
        c += F("<form method='POST' action='/controle'><input type='hidden' name='acao' value='ilum_hc'>"
        "<label>💡 Claridade desliga as (20:00-23:59 ou 00:00-08:00):</label>");
        addf(c, "<input type='time' name='hc' required value='%02d:%02d'>",
             ilumCfg.clarDesligaMin / 60, ilumCfg.clarDesligaMin % 60);
        c += F("<button type='submit' class='btn-g btn-sm'>💾 Salvar horario</button></form>");
        c += F("<form method='POST' action='/controle'><input type='hidden' name='acao' value='ilum_jh'>"
        "<label>🌿 Jardim desliga as (hora, 20-23 ou 0-8):</label>");
        addf(c, "<input type='number' name='jh' min='0' max='23' step='1' required value='%d'>", (int)ilumCfg.jardDesligaH);
        c += F("<button type='submit' class='btn-g btn-sm'>💾 Salvar horario</button></form>"
        "<form method='POST' action='/controle' style='margin-top:6px'><input type='hidden' name='acao' value='ilum_cal'>"
        "<button type='submit' class='btn-o btn-sm'>🔬 Medir consumo agora</button></form>"
        "<div class='lbl' style='color:#90a4ae;font-size:11px;margin-top:10px'>Uso nos ultimos dias (min / Wh):</div>"
        "<div style='overflow-x:auto'><table class='tb'><tr><th>Dia</th><th>Claridade</th><th>Jardim</th><th>Fonte</th></tr>");
        int linhas = 0;
        for (int i = 0; i < 7; i++) {
            const IlumDia& d = ilumHist[((int)histIndiceAtual - i + HIST_DIAS) % HIST_DIAS];
            if (d.ano == 0) continue;
            addf(c, "<tr><td>%02u/%02u</td><td>%u / %.0f</td><td>%u / %.0f</td><td>%u / %.0f</td></tr>", d.dia, d.mes,
                 d.minOn[0], d.ahX100[0] / 100.0f * vB, d.minOn[1], d.ahX100[1] / 100.0f * vB, d.minOn[2], d.ahX100[2] / 100.0f * vB);
            linhas++;
        }
        if (!linhas) c += F("<tr><td colspan='4'>Sem dados ainda</td></tr>");
        c += F("</table></div>");
    c += F(R"JS(<script>
function ilS(i,t){var e=document.getElementById(i);if(e)e.innerHTML=t;}
function aIl(){var x=new XMLHttpRequest();
 x.onreadystatechange=function(){if(x.readyState==4&&x.status==200){try{
  var d=JSON.parse(x.responseText);
  for(var k=0;k<3;k++){
   var t=d.on[k]?(d.rele[k]?'<span style="color:#fdd835">● LIGADA</span>':'<span style="color:#78909c">○ desligada ('+d.mot[k]+')</span>'):'<span style="color:#546e7a">○ desativada</span>';
   t+=' | Consumo: <b>'+(d.a[k]>0?d.a[k].toFixed(2)+' A (~'+Math.round(d.w[k])+' W)':'ainda nao medido')+'</b>';
   t+=' | '+(d.cal[k]>=0?'medido ha '+d.cal[k]+' dia(s)':'sem data de medicao');
   if(d.on[k]&&d.pend[k])t+=' | <span style="color:#fdd835">medicao pendente</span>';
   if(d.on[k]&&d.ah_dia[k]>0)t+='<br>Media diaria: '+d.ah_dia[k].toFixed(1)+' Ah (~'+Math.round(d.ah_dia[k]*d.vb)+' Wh)';
   ilS('ilx'+k,t);}
 }catch(e){}}};
 x.open('GET','/iluminacao',true);x.send();}
setInterval(aIl,3000);aIl();
</script>)JS");
}

void handleIluminacao() {
    if (!logado) { server.send(403); return; }
    float vB = (dadosBanco.tensaoTotal > 1.0f) ? dadosBanco.tensaoTotal : 12.0f;
    long hoje = ilumHojeDias();
    int cd[ILUM_N];
    for (int k = 0; k < ILUM_N; k++) cd[k] = (hoje && ilum.calDia[k]) ? (int)(hoje - ilum.calDia[k]) : -1;
    float ahDia[ILUM_N] = {0, 0, 0}; int nd = 0;
    for (int i = 0; i < 7; i++) {
        const IlumDia& d = ilumHist[((int)histIndiceAtual - i + HIST_DIAS) % HIST_DIAS];
        if (d.ano == 0) continue;
        for (int k = 0; k < ILUM_N; k++) ahDia[k] += d.ahX100[k] / 100.0f;
        nd++;
    }
    if (nd) for (int k = 0; k < ILUM_N; k++) ahDia[k] /= nd;

    char buf[1000];
    snprintf(buf, sizeof(buf),
        "{\"on\":[%s,%s,%s],\"rele\":[%s,%s,%s],\"a\":[%.2f,%.2f,%.2f],\"w\":[%.0f,%.0f,%.0f],\"cal\":[%d,%d,%d],"
        "\"pend\":[%s,%s,%s],\"cal_ativo\":%s,\"cal_k\":%d,\"mot\":[\"%s\",\"%s\",\"%s\"],"
        "\"ah_dia\":[%.1f,%.1f,%.1f],\"jh\":%d,\"vb\":%.1f,\"tot_a\":%.2f}",
        tf(ilumCfg.claridade), tf(ilumCfg.jardim), tf(ilumCfg.fonte),
        tf(estados.lampExt), tf(estados.lampJardim), tf(estados.fonte),
        ilum.A[0], ilum.A[1], ilum.A[2], ilum.A[0] * vB, ilum.A[1] * vB, ilum.A[2] * vB,
        cd[0], cd[1], cd[2], tf(ilumPend(0)), tf(ilumPend(1)), tf(ilumPend(2)),
        tf(ilumCalAtiva()), (int)(ilum.k < 0 ? 0 : ilum.k),
        ilumMotivoOff(0), ilumMotivoOff(1), ilumMotivoOff(2),
        ahDia[0], ahDia[1], ahDia[2], (int)ilumCfg.jardDesligaH, vB, ilumConsumoLigado());
    server.send(200, "application/json", buf);
}

// ═══ BLOCO 38 — PREVISÃO SOLAR (página) ═══
void handlePrevisao() {
    if (!logado) { server.sendHeader("Location","/login"); server.send(302); return; }
    String msg = "";

    if (server.method() == HTTP_POST) {
        String acao = server.arg("acao");
        if (acao == "config_prev") {
            String sLat = server.arg("lat"), sLon = server.arg("lon");
            String sPkw = server.arg("painel_kw"), sCtl = server.arg("ctrl_a");
            sLat.trim(); sLon.trim(); sPkw.trim(); sCtl.trim();
            sLat.replace(',', '.'); sLon.replace(',', '.');
            sPkw.replace(',', '.'); sCtl.replace(',', '.');

            float lat = sLat.toFloat(), lon = sLon.toFloat();
            float pkw = sPkw.toFloat();
            float ctl = sCtl.length() ? sCtl.toFloat() : 0.0f;
            bool ativ = (server.arg("ativa") == "1");

            if (sLat.length() == 0 || sLon.length() == 0) msg = "<div class='er'>Informe latitude e longitude</div>";
            else if (pkw <= 0 || pkw > 100)   msg = "<div class='er'>Potencia 0.1-100kW</div>";
            else if (lat < -90 || lat > 90)   msg = "<div class='er'>Latitude invalida</div>";
            else if (lon < -180 || lon > 180) msg = "<div class='er'>Longitude invalida</div>";
            else if (ctl < 0 || ctl > 500)    msg = "<div class='er'>Controlador: 0 a 500 A</div>";
            else {
                cfgPrevisao.latitude = lat; cfgPrevisao.longitude = lon;
                cfgPrevisao.painelKW = pkw; cfgPrevisao.controladorA = ctl;
                cfgPrevisao.ativa = ativ;   cfgPrevisao.configurada = true;
                salvarConfigPrevisao();
                if (ativ && WiFi.status() == WL_CONNECTED) { previsao.valido = false; tUltimaPrevisao = 0; }
                adicionarLog("Prev config salva");
                msg = "<div class='ok'>✓ Configurado!</div>";
            }
        } else if (acao == "buscar_agora") {
            previsao.valido = false; tUltimaPrevisao = 0; esp_task_wdt_reset();
            msg = buscarPrevisaoOpenMeteo()
                ? "<div class='ok'>✓ Atualizado!</div>"
                : "<div class='er'>✗ Falha. Verifique WiFi.</div>";
        } else if (acao == "reset_calib_prev") {
            cfgPrevisao.fatorCalib = PREV_FATOR_INICIAL; salvarConfigPrevisao();
            estPrev.err = estPrev.prev = estPrev.real = 0;
            estPrev.n = 0;
            estPrev.hErr = estPrev.hPrev = estPrev.hReal = 0;
            estPrev.hN = 0;
            memset(&estMod, 0, sizeof(estMod));
            for (int m = 0; m < PREV_MODELOS; m++) estMod.peso[m] = 1.0f;
            prefs.begin("rrfs_prev", false);
            prefs.putFloat("st_err", 0); prefs.putFloat("st_prev", 0); prefs.putFloat("st_real", 0);
            prefs.putUShort("st_n", 0); prefs.putBytes("mstat", &estMod, sizeof(estMod));
            prefs.end();
            if (previsao.valido) calcularAhPrevisto();
            adicionarLog("Calib prev reset"); msg = "<div class='ok'>✓ Reset OK</div>";
        }
    }

    paginaInicio("RRFS Energia - Previsao");
    String c = msg;
    EstimativaTempo est = calcularTempoRestante();

    c += F("<h3>🔋 Energia da Bateria Agora</h3>");
    if (bmsFresca()) {
        addf(c,
             "<div class='grid2'>"
             "<div class='pd'><div class='dt'>Utilizavel ate a reserva</div>"
             "<div id='pv_disp' class='dv'>%.1f Ah</div>"
             "<div class='ds'>SOC %.0f%% | reserva %.0f%%</div></div>"
             "<div class='pd'><div class='dt' id='pv_t_lbl'>Tempo</div>"
             "<div id='pv_tempo' class='dv'>--</div>"
             "<div id='pv_t_sub' class='ds'>--</div></div></div>",
             est.ahDisp, dadosBMS.soc, protecao.reservaPct);
    } else {
        c += F("<div class='wn'>BMS sem dados</div>");
    }
    server.sendContent(c);
    c = "";

    if (cfgPrevisao.configurada && cfgPrevisao.ativa) {
        c += F("<h3>🎯 Precisao da Previsao</h3>"
        "<div class='pd' style='border-color:#01579b;background:#0a1a2a'>"
        "<div class='dt' style='color:#81d4fa'>Taxa de acerto (ultimos ~3 dias)</div>"
        "<div id='pa_acc' class='dv' style='color:#e1f5fe'>--</div>"
        "<div class='bb'><div id='pa_bar' class='bv' style='width:0%'></div></div>"
        "<div id='pa_bias' class='ds' style='font-size:11px;line-height:1.5'>--</div>"
        "<div id='pa_hoje' class='ds' style='font-size:11px;line-height:1.5;margin-top:4px'>--</div>"
        "<div id='pa_mod' class='ds' style='font-size:11px;line-height:1.6;margin-top:6px;color:#90caf9'>--</div>"
        "<div class='ds' style='margin-top:6px;line-height:1.5'>"
        "O painel deve gerar IGUAL OU ACIMA do previsto. Horas em que a bateria esta cheia "
        "(SOC &ge; 92%) ou ha sobra solar nao contam: o painel so entrega o que a casa consome. "
        "Os 8 modelos meteorologicos ganham peso conforme acertam.</div></div>");
        server.sendContent(c);
        c = "";
    }

    c += F("<h3>⚙️ Configurar</h3>"
    "<form method='POST' action='/previsao'>"
    "<input type='hidden' name='acao' value='config_prev'>"
    "<div class='nf' style='font-size:11px'>No Google Maps, clique com o botao direito "
    "no local do painel e toque nas coordenadas para copiar. Cole no campo Latitude.</div>"
    "<button type='button' class='btn-s btn-sm' onclick='abrirMapa()'>📍 Abrir Google Maps</button>"
    "<label>Latitude:</label>");
    addf(c, "<input type='text' inputmode='decimal' autocomplete='off' name='lat' id='lat' required value='%.6f'>", cfgPrevisao.latitude);
    c += F("<label>Longitude:</label>");
    addf(c, "<input type='text' inputmode='decimal' autocomplete='off' name='lon' id='lon' required value='%.6f'>", cfgPrevisao.longitude);
    c += F("<label>Potencia dos paineis (kW):</label>");
    addf(c, "<input type='text' inputmode='decimal' name='painel_kw' required value='%.2f'>",
         cfgPrevisao.painelKW > 0 ? cfgPrevisao.painelKW : 1.0f);
    c += F("<label>Controlador de carga (A) - 0 = sem limite:</label>");
    addf(c, "<input type='text' inputmode='decimal' name='ctrl_a' value='%.0f'>", cfgPrevisao.controladorA);

    float vB = (dadosBanco.tensaoTotal > 1.0f) ? dadosBanco.tensaoTotal : 12.0f;
    if (cfgPrevisao.controladorA > 0)
        addf(c, "<div class='nf' style='font-size:11px'>Limite do controlador: %.0f A x %.1f V = <b>%.0f W</b>.</div>",
             cfgPrevisao.controladorA, vB, cfgPrevisao.controladorA * vB);
    else
        c += F("<div class='nf' style='font-size:11px'>Sem limite: a previsao usa so a potencia dos paineis.</div>");

    c += F("<label>Ativar:</label><select name='ativa'>");
    c += cfgPrevisao.ativa
        ? F("<option value='1' selected>Sim</option><option value='0'>Nao</option>")
        : F("<option value='1'>Sim</option><option value='0' selected>Nao</option>");
    c += F("</select>");
    addf(c, "<div class='nf' style='font-size:11px'>Fator calibracao: %.3f</div>", cfgPrevisao.fatorCalib);
    c += F("<button type='submit' class='btn-g'>💾 Salvar</button></form><h3>☀️ Status</h3>");
    server.sendContent(c);
    c = "";

    if (!cfgPrevisao.configurada) c += F("<div class='wn'>Nao configurada</div>");
    else if (!cfgPrevisao.ativa)  c += F("<div class='wn'>Desativada</div>");
    else if (!previsao.valido) {
        c += F("<div class='wn'>Aguardando dados...</div>"
        "<form method='POST' action='/previsao'><input type='hidden' name='acao' value='buscar_agora'>"
        "<button type='submit' class='btn-o btn-sm'>↻ Buscar Agora</button></form>");
    } else {
        c += F("<form method='POST' action='/previsao'><input type='hidden' name='acao' value='buscar_agora'>"
        "<button type='submit' class='btn-o btn-sm'>↻ Atualizar</button></form>"
        "<form method='POST' action='/previsao' style='margin-top:4px'>"
        "<input type='hidden' name='acao' value='reset_calib_prev'>"
        "<button type='submit' class='btn-s btn-sm'>↻ Reset Calib</button></form>"
        "<h3>⏱️ Previsao</h3>"
        "<div class='grid2'>"
        "<div class='pd'><div class='dt'>Esta hora</div><div id='pv_h' class='dv'>--</div></div>"
        "<div class='pd'><div class='dt'>Restante hoje</div><div id='pv_r' class='dv'>--</div>"
        "<div class='ds'>Ate meia-noite</div></div></div>"
        "<h3>📅 7 Dias</h3>");
        server.sendContent(c);
        c = "";

        struct tm tA; bool tT = obterTempoAtual(tA);
        float mx = 0;
        for (int x = 0; x < PREV_DIAS; x++) if (previsao.ahDia[x] > mx) mx = previsao.ahDia[x];
        for (int d = 0; d < PREV_DIAS; d++) {
            char nd[16];
            if (d == 0)      snprintf(nd, sizeof(nd), "Hoje");
            else if (d == 1) snprintf(nd, sizeof(nd), "Amanha");
            else if (tT) {
                struct tm td = tA; td.tm_mday += d; mktime(&td);
                snprintf(nd, sizeof(nd), "%02d/%02d", td.tm_mday, td.tm_mon + 1);
            } else snprintf(nd, sizeof(nd), "Dia+%d", d);
            float pt = mx > 0 ? (previsao.ahDia[d] / mx) * 100.0f : 0;
            addf(c,
                 "<div style='margin:4px 0'>"
                 "<div style='display:flex;justify-content:space-between;font-size:11px;margin-bottom:2px'>"
                 "<span style='color:#90a4ae'>%s</span>"
                 "<span style='color:#fdd835;font-weight:bold'>%.1f Ah · %.0f Wh</span></div>"
                 "<div class='bb'><div class='bv' style='width:%d%%;background:%s'></div></div></div>",
                 nd, previsao.ahDia[d], previsao.ahDia[d] * vB, (int)pt, d == 0 ? "#0277bd" : "#1b5e20");
            server.sendContent(c);
            c = "";
        }
    }

    c += F(R"JS(<script>
function abrirMapa(){
 var la=document.getElementById('lat').value.replace(',','.').trim();
 var lo=document.getElementById('lon').value.replace(',','.').trim();
 var u='https://www.google.com/maps';
 if(la&&lo&&!isNaN(la)&&!isNaN(lo)&&(parseFloat(la)!==0||parseFloat(lo)!==0))
  u='https://www.google.com/maps/search/?api=1&query='+encodeURIComponent(la+','+lo);
 window.open(u,'_blank','noopener');
}
document.getElementById('lat').addEventListener('input',function(){
 var m=this.value.match(/(-?\d+[.]\d+)\s*[,;\s]\s*(-?\d+[.]\d+)/);
 if(m){this.value=m[1];document.getElementById('lon').value=m[2];}
});
function sT(id,t){var e=document.getElementById(id);if(e)e.innerHTML=t;}
function aD(){var x=new XMLHttpRequest();
 x.onreadystatechange=function(){if(x.readyState==4&&x.status==200){
 try{var d=JSON.parse(x.responseText);
  var vb=d.v_banco>1?d.v_banco:12;
  sT('pv_h',d.ah_prev_h.toFixed(2)+' Ah · '+Math.round(d.ah_prev_h*vb)+' W');
  sT('pv_r',d.ah_prev_r.toFixed(2)+' Ah · '+Math.round(d.ah_prev_r*vb)+' Wh');
  sT('pv_disp',d.ah_disp.toFixed(1)+' Ah · '+Math.round(d.ah_disp*vb)+' Wh');
  if(d.tempo_val){
   var hm=d.tempo_h+'h '+(d.tempo_m<10?'0':'')+d.tempo_m+'min';
   if(d.tempo_carg){sT('pv_t_lbl','Para carregar 100%');sT('pv_tempo',hm);sT('pv_t_sub','faltam '+d.ah_falta.toFixed(1)+' Ah');}
   else{sT('pv_t_lbl','Ate a reserva');sT('pv_tempo',hm);sT('pv_t_sub','consumo '+Math.abs(d.ib).toFixed(1)+' A');}
  }else{sT('pv_t_lbl',d.prot?'PROTECAO ATIVA':'Tempo');sT('pv_tempo','--');sT('pv_t_sub','sem corrente para estimar');}
 }catch(e){}}};
 x.open('GET','/dados',true);x.send();}
setInterval(aD,5000);aD();
function cAcc(a){return a>=85?'#43a047':a>=70?'#9ccc65':a>=50?'#ef6c00':'#ef5350';}
function qAcc(a){return a>=85?'Excelente':a>=70?'Boa':a>=50?'Regular':'Fraca';}
var NM=['ECMWF','GFS','ICON','GEM','Meteo-France','JMA','UKMO','CMA'];
function aPS(){var x=new XMLHttpRequest();
 x.onreadystatechange=function(){if(x.readyState==4&&x.status==200){
  try{var s=JSON.parse(x.responseText);
   if(!document.getElementById('pa_acc'))return;
   var mt='';
   if(s.mu){mt='Modo modelo unico (best match). Modelos multiplos indisponiveis agora.';}
   else{mt='Pesos dos modelos: ';for(var i=0;i<s.mw.length;i++){if(s.mo[i])mt+=NM[i]+' <b>'+Math.round(s.mw[i]*100)+'%</b> · ';}}
   sT('pa_mod',mt);
   if(s.acc<0){
    sT('pa_acc','Coletando dados...');
    sT('pa_bias','Horas avaliadas: '+s.n+' de 5 necessarias. Precisa de horas com sol e bateria abaixo de 92%.');
    sT('pa_hoje','');
   }else{
    var c=cAcc(s.acc);
    sT('pa_acc','<span style="color:'+c+'">'+s.acc.toFixed(0)+'% — '+qAcc(s.acc)+'</span>');
    var b=document.getElementById('pa_bar');
    if(b){b.style.width=s.acc+'%';b.style.background=c;b.textContent=s.acc.toFixed(0)+'%';}
    var dif=s.bias-100,tb;
    if(Math.abs(dif)<5)tb='Sem tendencia: real e previsto estao proximos.';
    else if(dif<0)tb='O real tem ficado '+Math.abs(dif).toFixed(0)+'% <b>abaixo</b> da previsao (o sistema ajusta o fator aos poucos).';
    else tb='O real tem ficado '+dif.toFixed(0)+'% <b>acima</b> da previsao (bom: previsao conservadora).';
    sT('pa_bias',tb+'<br>Horas avaliadas: '+s.n+' | Fator de calibracao: '+s.fator.toFixed(3));
    if(s.hn>=2)sT('pa_hoje','Hoje ('+s.hn+' h avaliadas): real '+s.h_real.toFixed(1)+' Ah x previsto '+s.h_prev.toFixed(1)+' Ah | acerto hora a hora '+s.hacc.toFixed(0)+'%');
    else sT('pa_hoje','Hoje: ainda poucas horas avaliadas.');
   }
  }catch(e){}}};
 x.open('GET','/prevstat',true);x.send();}
setInterval(aPS,10000);aPS();
</script>)JS");
    server.sendContent(c);
    paginaFim(true);
}

// ═══ BLOCO 39 — HISTÓRICO + PADRÕES DE CONSUMO (página) ═══
static void enviarSeTiver(String& c) {
    if (c.length() == 0) return;
    server.sendContent(c);
    c = "";
}

// ps: 0 parado | 1 sobra solar | 2 estabilizando | 3 estavel | 4 subindo | 5 padrao CONHECIDO | 6 evento NOVO
static void padStatusAtual(int& ps, int& pk, float& extra, float& elapS) {
    ps = 0; pk = 0; extra = 0.0f; elapS = 0.0f;
    unsigned long agora = millis();
    if (!pad.iniciado || modoTeste || otaAtivo || !bmsFresca()) return;

    extra = pad.xs - pad.base;
    if (extra < 0.0f) extra = 0.0f;

    if (pad.sobraAnt)          { ps = 1; return; }
    if (agora < pad.ignoraAte) { ps = 2; return; }

    if (pad.emEvento) {
        elapS = (float)(agora - pad.tIni) / 1000.0f;
        float mediaAteAgora = (elapS > 1.0f) ? pad.somaAs / elapS : extra;
        int best = -1; float bd = 1e9f;
        for (int c = 0; c < padNCl; c++) {
            if (!padCl[c].valido) continue;
            float ta = fmaxf(0.5f, 0.20f * padCl[c].cA);
            float d1 = fabsf(extra         - padCl[c].cA) / ta;
            float d2 = fabsf(mediaAteAgora - padCl[c].cA) / ta;
            float da = (d1 < d2) ? d1 : d2;
            if (elapS > padCl[c].cDur * 2.5f + 30.0f) continue;
            if (da <= 1.0f && da < bd) { bd = da; best = c; }
        }
        if (best >= 0) { ps = 5; pk = best + 1; }
        else           { ps = 6; }
        return;
    }
    ps = (pad.tSub != 0) ? 4 : 3;
}

static void fmtDur(char* o, size_t n, float s) {
    uint32_t u = (uint32_t)s;
    if (u >= 3600)    snprintf(o, n, "%luh%02lum", (unsigned long)(u / 3600), (unsigned long)((u % 3600) / 60));
    else if (u >= 60) snprintf(o, n, "%lumin", (unsigned long)(u / 60));
    else              snprintf(o, n, "%lus", (unsigned long)u);
}

static void padHorarios(const ClusterPad& k, char* out, size_t n) {
    out[0] = 0; size_t len = 0; int q = 0;
    for (int h = 0; h < 24 && q < 8; h++) {
        if (k.rate[h] < 0.15f) continue;
        int r = snprintf(out + len, n - len, "%02dh(~%d%%) ", h, (int)fminf(99.0f, k.rate[h] * 100.0f));
        if (r < 0 || (size_t)r >= n - len) break;
        len += r; q++;
    }
    if (!q) snprintf(out, n, "--");
}

static void padProximas(const ClusterPad& k, int hNow, char* out, size_t n) {
    out[0] = 0; size_t len = 0; int q = 0;
    for (int s = 0; s < 24 && q < 3; s++) {
        int ab = hNow + s, h = ab % 24;
        if (k.rate[h] < 0.15f) continue;
        int r = snprintf(out + len, n - len, "%s%s %02dh (~%d%%)", q ? ", " : "",
                         ab >= 24 ? "amanha" : "hoje", h, (int)fminf(99.0f, k.rate[h] * 100.0f));
        if (r < 0 || (size_t)r >= n - len) break;
        len += r; q++;
    }
    if (!q) snprintf(out, n, "sem previsao");
}

static void htmlEventosDia(String& c, const DiaPadroes& p, float vB) {
    if (p.n == 0) { c += F("<div class='nf'>Nenhum evento de consumo forte registrado neste dia.</div>"); return; }
    c += F("<div style='overflow-x:auto'><table class='tb'><tr>"
    "<th>Inicio</th><th>Dur.</th><th>+A</th><th>W</th><th>Wh</th><th>Sol</th><th>Pad.</th></tr>");
    uint8_t ord[PAD_EV_DIA_MAX];
    for (uint8_t i = 0; i < p.n; i++) ord[i] = i;
    for (uint8_t i = 1; i < p.n; i++) {
        uint8_t k = ord[i]; int j = i - 1;
        while (j >= 0 && p.ev[ord[j]].iniMin > p.ev[k].iniMin) { ord[j+1] = ord[j]; j--; }
        ord[j+1] = k;
    }
    float somaWh = 0, somaAh = 0;
    for (uint8_t i = 0; i < p.n; i++) {
        const EvPadrao& e = p.ev[ord[i]];
        float media = e.mediaDA / 10.0f;
        float ah = media * e.durS / 3600.0f;
        somaAh += ah; somaWh += ah * vB;
        char dur[16], pid[8];
        fmtDur(dur, sizeof(dur), e.durS);
        int ci = padAchaCluster(media, (float)e.durS, false);
        if (ci >= 0) snprintf(pid, sizeof(pid), "#%d", ci + 1); else snprintf(pid, sizeof(pid), "novo");
        addf(c, "<tr><td>%02u:%02u</td><td>%s</td><td>+%.1f</td><td>%.0f</td><td>%.0f</td><td>%u%%</td><td>%s</td></tr>",
             e.iniMin / 60, e.iniMin % 60, dur, media, media * vB, ah * vB, e.solarPct, pid);
    }
    c += F("</table></div>");
    addf(c, "<div class='nf' style='font-size:11px'>Total dos eventos: <b>%.0f Wh</b> (%.1f Ah)%s</div>",
         somaWh, somaAh, p.perdidos ? " — alguns eventos fracos nao couberam no registro do dia" : "");
}

static void htmlHorasDia(String& c, const RegistroDia& d, const DiaPadroes* p) {
    c += F("<div style='overflow-x:auto'><table class='tb'><tr>"
    "<th>Hora</th><th>Painel</th><th>Casa</th><th>Bat+</th><th>Bat-</th><th>Base</th></tr>");
    for (int h = 0; h < 24; h++) {
        const RegistroHora& r = d.horas[h];
        if (r.painelAh < 0.005f && r.casaAh < 0.005f && r.batCargAh < 0.005f && r.batDescAh < 0.005f) continue;
        char base[12] = "--";
        if (p && p->base[h] != 255) snprintf(base, sizeof(base), "%.1fA", p->base[h] / 10.0f);
        addf(c, "<tr><td>%02dh</td><td style='color:#fdd835'>%.1f</td><td style='color:#4fc3f7'>%.1f</td>"
        "<td style='color:#43a047'>%.1f</td><td style='color:#ef6c00'>%.1f</td><td>%s</td></tr>",
        h, r.painelAh, r.casaAh, r.batCargAh, r.batDescAh, base);
    }
    c += F("</table></div>");
}

static bool slotDiaValido(int i, RegistroDia& d, const DiaPadroes*& p) {
    int slot = ((int)histIndiceAtual - i + HIST_DIAS) % HIST_DIAS;
    bool ok = (i == 0) ? (d = histDiaAtual, true) : carregarDiaFlash(slot, d);
    if (!ok || !d.valido) return false;
    const DiaPadroes& q = padHist[slot];
    p = (q.ano == d.ano && q.mes == d.mes && q.dia == d.dia) ? &q : nullptr;
    return true;
}

static void htmlPadroesAprendidos(String& c, float vB, int hNow, bool tOk) {
    if (padNCl == 0) {
        c += F("<div class='nf' style='font-size:11px'>Nenhum equipamento forte recorrente identificado ainda.</div>");
        return;
    }
    int psAtual, pkAtual; float exA, elA;
    padStatusAtual(psAtual, pkAtual, exA, elA);

    float evDiaAh = 0;
    for (int k = 0; k < padNCl; k++) {
        const ClusterPad& cl = padCl[k];
        char dur[16], hs[96], nx[96];
        fmtDur(dur, sizeof(dur), cl.cDur);
        padHorarios(cl, hs, sizeof(hs));
        if (tOk) padProximas(cl, hNow, nx, sizeof(nx)); else snprintf(nx, sizeof(nx), "--");
        evDiaAh += cl.porDia * cl.eAh;
        bool agoraAtivo = (psAtual == 5 && pkAtual == k + 1);
        addf(c, "<div class='pd' style='border-color:%s;background:#12081a'>"
        "<div class='dt' style='color:#ce93d8'>🧩 Padrao %d — +%.1f A (~%.0f W) por ~%s%s</div>"
        "<div class='ds' style='font-size:11px;line-height:1.7;color:#b0bec5'>"
        "Pico: +%.0f A | Energia por vez: <b>%.2f Ah (%.0f Wh)</b><br>"
        "Frequencia: <b>%.1f vez(es)/dia</b> | Consumo no dia: <b>%.0f Wh</b> (%.1f Ah)<br>",
             agoraAtivo ? "#43a047" : "#7b1fa2", k + 1, cl.cA, cl.cA * vB, dur,
             agoraAtivo ? " — <span style='color:#a5d6a7'>EM ANDAMENTO</span>" : "",
             cl.picoA, cl.eAh, cl.eAh * vB,
             cl.porDia, cl.porDia * cl.eAh * vB, cl.porDia * cl.eAh);
        addf(c, "Horarios tipicos: %s<br>Proximas vezes: <b>%s</b><br>"
        "Ja ocorreu hoje: <b>%d</b> | Falta hoje: <b>%.1f</b> | Painel cobria: %.0f%%</div></div>",
        hs, nx, (int)cl.feitos, cl.restHoje, cl.solarPct);
        enviarSeTiver(c);
    }
    float baseDiaAh = 0;
    for (int h = 0; h < 24; h++) baseDiaAh += plano.baseOk[h] ? plano.baseP[h] : plano.consBase;
    addf(c, "<div class='sc' style='text-align:center'><div class='lbl'>Consumo estimado da casa por dia (sem cargas externas)</div>"
    "<div class='val' style='color:#4fc3f7'>%.0f Wh</div>"
    "<div class='sub'>Base %.0f Wh + padroes %.0f Wh | %.1f Ah no total</div></div>",
    (baseDiaAh + evDiaAh) * vB, baseDiaAh * vB, evDiaAh * vB, baseDiaAh + evDiaAh);
    addf(c, "<div class='nf' style='font-size:11px'>Aprendido com <b>%d dia(s)</b> e <b>%d h</b> monitoradas "
    "(dias recentes pesam mais; horas de sobra solar nao contam). Ainda esperado hoje: <b>%.1f Ah</b> (%.0f Wh).</div>",
         (int)padDias, (int)padHorasCob, plano.evRestAh, plano.evRestAh * vB);
}

static void historicoDetalhe(int idia) {
    RegistroDia d; const DiaPadroes* p = nullptr;
    paginaInicio("RRFS Energia - Dia");
    String c;
    float vB = (dadosBanco.tensaoTotal > 1.0f) ? dadosBanco.tensaoTotal : 12.0f;
    if (idia < 0 || idia >= HIST_DIAS || idia >= (int)histTotalDias || !slotDiaValido(idia, d, p)) {
        c = F("<div class='er'>Dia nao encontrado</div>");
    } else {
        addf(c, "<h3>📅 %02d/%02d/%04d%s</h3>", d.dia, d.mes, d.ano, idia == 0 ? " (hoje)" : "");
        addf(c, "<div class='grid2'>"
        "<div class='sc' style='text-align:center'><div class='lbl'>☀️ Painel</div><div class='val' style='color:#fdd835'>%.1fAh</div></div>"
        "<div class='sc' style='text-align:center'><div class='lbl'>🏠 Casa</div><div class='val' style='color:#4fc3f7'>%.1fAh</div></div>"
        "<div class='sc' style='text-align:center'><div class='lbl'>↑ Bateria carregou</div><div class='val' style='color:#43a047'>%.1fAh</div></div>"
        "<div class='sc' style='text-align:center'><div class='lbl'>↓ Bateria cedeu</div><div class='val' style='color:#ef6c00'>%.1fAh</div></div></div>",
        d.totalPainelAh, d.totalCasaAh, d.totalBatCargAh, d.totalBatDescAh);
        if (p) {
            int hc = 0; for (int h = 0; h < 24; h++) if (p->cob & (1UL << h)) hc++;
            addf(c, "<div class='nf' style='font-size:11px'>🧩 Eventos fortes: <b>%d</b> | horas monitoradas: <b>%d</b> | "
            "flutuacao da base: ±%.1f A</div>", (int)p->n, hc, p->flut / 10.0f);

            c += F("<h3>🧩 Resumo por padrao</h3>");
            if (p->n == 0) {
                c += F("<div class='nf'>Sem eventos neste dia.</div>");
            } else {
                float cnt[PAD_CLUSTERS + 1], wh[PAD_CLUSTERS + 1];
                for (int i = 0; i <= PAD_CLUSTERS; i++) { cnt[i] = 0; wh[i] = 0; }
                for (int k = 0; k < p->n; k++) {
                    float media = p->ev[k].mediaDA / 10.0f;
                    int ci = padAchaCluster(media, (float)p->ev[k].durS, false);
                    if (ci < 0 || ci >= PAD_CLUSTERS) ci = PAD_CLUSTERS;
                    cnt[ci] += 1; wh[ci] += media * p->ev[k].durS / 3600.0f * vB;
                }
                c += F("<div style='overflow-x:auto'><table class='tb'><tr><th>Padrao</th><th>Vezes</th><th>Wh no dia</th></tr>");
                float tot = 0;
                for (int i = 0; i <= PAD_CLUSTERS; i++) {
                    if (cnt[i] <= 0) continue;
                    tot += wh[i];
                    if (i < PAD_CLUSTERS && i < padNCl)
                        addf(c, "<tr><td>#%d +%.1fA (~%.0fW)</td><td>%.0f</td><td>%.0f</td></tr>",
                             i + 1, padCl[i].cA, padCl[i].cA * vB, cnt[i], wh[i]);
                    else
                        addf(c, "<tr><td>Outros</td><td>%.0f</td><td>%.0f</td></tr>", cnt[i], wh[i]);
                }
                addf(c, "<tr><td><b>Total</b></td><td></td><td><b>%.0f</b></td></tr></table></div>", tot);
            }
            c += F("<h3>⚡ Eventos do dia</h3>");
            htmlEventosDia(c, *p, vB);
        } else {
            c += F("<h3>🧩 Padroes de consumo do dia</h3><div class='nf'>Sem dados de padroes para este dia.</div>");
        }
        c += F("<h3>🕐 Hora a hora (Ah)</h3><div class='nf' style='font-size:10px'>Base = consumo estavel da casa, sem eventos e sem cargas externas.</div>");
        htmlHorasDia(c, d, p);
    }
    c += F("<form method='GET' action='/historico'><button type='submit' class='btn-s btn-sm' style='margin-top:10px'>← Voltar ao historico</button></form>");
    server.sendContent(c);
    paginaFim(true);
}

void handleHistorico() {
    if (!logado) { server.sendHeader("Location","/login"); server.send(302); return; }
    if (server.hasArg("dia")) { historicoDetalhe(server.arg("dia").toInt()); return; }

    paginaInicio("RRFS Energia - Historico");
    String c;
    struct tm t; bool tOk = obterTempoAtual(t);
    float vB = (dadosBanco.tensaoTotal > 1.0f) ? dadosBanco.tensaoTotal : 12.0f;

    c += F("<h3>📈 Totais Acumulados</h3><div class='grid2'>");
    auto cT=[&](const char* ico,const char* nm,float ah,const char* cor){
        addf(c, "<div class='sc' style='text-align:center'><div class='lbl'>%s %s</div>"
                "<div class='val' style='color:%s'>%.1fAh</div></div>", ico, nm, cor, ah);
    };
    cT("☀️","Painel", contadores.painelAh,  "#fdd835");
    cT("🏠","Casa",   contadores.casaAh,    "#4fc3f7");
    cT("↑","Bat+",    contadores.batCargAh, "#43a047");
    cT("↓","Bat-",    contadores.batDescAh, "#ef6c00");
    c += F("</div>");
    enviarSeTiver(c);

    DiaPadroes& hj = padHoje();
    int hcob = 0; for (int h = 0; h < 24; h++) if (hj.cob & (1UL << h)) hcob++;

    c += F("<h3>🧩 Hoje — como o sistema conhece o consumo da casa</h3>");

    int ps, pk; float exA, elA;
    padStatusAtual(ps, pk, exA, elA);
    switch (ps) {
        case 0: c += F("<div class='nf' style='font-size:11px'>⚪ Detector aguardando BMS e relogio NTP.</div>"); break;
        case 1: c += F("<div class='nf' style='font-size:11px'>☀️ Sobra solar: o consumo vem dos paineis, nada e aprendido.</div>"); break;
        case 2: c += F("<div class='nf' style='font-size:11px'>⏳ Estabilizando apos uma carga mudar de estado.</div>"); break;
        case 3: addf(c, "<div class='ok' style='font-size:12px'>🟢 Corrente estavel: %.1f A (%.0f W), flutuacao ±%.1f A</div>",
            pad.base, pad.base * vB, pad.dev); break;
        case 4: c += F("<div class='wn' style='font-size:12px'>🟡 Corrente subindo, confirmando se e um evento...</div>"); break;
        case 5: {
            char dur[16], dh[16]; fmtDur(dur, sizeof(dur), padCl[pk-1].cDur); fmtDur(dh, sizeof(dh), elA);
            addf(c, "<div class='nf' style='font-size:12px;background:#01579b'>🔵 Padrao conhecido <b>#%d</b> em andamento: +%.1f A (~%.0f W) ha %s "
            "(tipico: +%.1f A por ~%s). Consumo temporario ja previsto.</div>",
                 pk, exA, exA * vB, dh, padCl[pk-1].cA, dur); break;
        }
        case 6: {
            char dh[16]; fmtDur(dh, sizeof(dh), elA);
            addf(c, "<div class='nf' style='font-size:12px;background:#4a148c'>🟣 Corrente NOVA: +%.1f A (~%.0f W) ha %s. "
            "Nao bate com nenhum padrao salvo: sera registrada ao terminar e aprendida.</div>",
            exA, exA * vB, dh); break;
        }
    }

    if (!plano.usaPadroes)
        addf(c, "<div class='nf' style='font-size:11px'>🔎 Aprendendo a rotina: <b>%d de %d h</b> de dados. "
        "Ate completar, o planejador <b>nao</b> desliga as cargas externas.</div>",
        (int)padHorasCob, (int)PAD_MIN_HORAS_APR);
    addf(c, "<div class='grid3'>"
    "<div class='sc' style='text-align:center'><div class='lbl'>Base agora</div><div class='val' style='font-size:16px;color:#4fc3f7'>%.1fA</div><div class='sub'>%.0fW</div></div>"
    "<div class='sc' style='text-align:center'><div class='lbl'>Flutuacao</div><div class='val' style='font-size:16px'>±%.1fA</div></div>"
    "<div class='sc' style='text-align:center'><div class='lbl'>Eventos hoje</div><div class='val' style='font-size:16px;color:#ce93d8'>%d</div></div></div>",
    plano.consBase, plano.consBase * vB, pad.iniciado ? pad.dev : 0.0f, (int)hj.n);
    addf(c, "<div class='nf' style='font-size:10px'>Horas monitoradas hoje: %d | dias aprendidos: %d | horas totais: %d</div>",
         hcob, (int)padDias, (int)padHorasCob);

    c += F("<div class='lbl' style='color:#90a4ae;font-size:11px;margin-top:8px'>Eventos ja detectados hoje:</div>");
    enviarSeTiver(c);
    htmlEventosDia(c, hj, vB);
    enviarSeTiver(c);

    c += F("<h3>📚 Padroes aprendidos</h3>");
    if (!plano.usaPadroes)
        c += F("<div class='nf' style='font-size:11px'>Os padroes abaixo ainda sao parciais.</div>");
    enviarSeTiver(c);
    htmlPadroesAprendidos(c, vB, tOk ? t.tm_hour : 0, tOk);
    enviarSeTiver(c);

    if (plano.usaPadroes && tOk) {
        c += F("<div class='lbl' style='color:#90a4ae;font-size:11px;margin-top:8px'>Previsao de consumo das proximas horas (base + eventos esperados):</div>"
        "<div style='overflow-x:auto'><table class='tb'><tr><th>Hora</th><th>Base</th><th>Eventos</th><th>Total</th><th>Solar prev.</th></tr>");
        int idx = getIndiceHoraAtual();
        for (int i = 0; i < 12; i++) {
            int ab = t.tm_hour + i; if (ab >= 72) break;
            int h = ab % 24;
            float base = plano.baseOk[h] ? plano.baseP[h] : plano.consBase;
            if (i == 0) base = plano.consBase;
            float ev = plano.evAbs[ab];
            float sol = (idx >= 0 && idx + i < PREV_TOTAL_HORAS) ? previsao.ahPrevisto[idx + i] : 0.0f;
            addf(c, "<tr><td>%02dh%s</td><td>%.1f</td><td style='color:#ce93d8'>%.1f</td><td style='color:#4fc3f7'>%.1f</td><td style='color:#fdd835'>%.1f</td></tr>",
                 h, ab >= 24 ? "+1" : "", base, ev, base + ev, sol);
        }
        c += F("</table></div><div class='nf' style='font-size:10px'>Valores em Ah. Nao inclui as cargas externas (claridade, jardim, fonte).</div>");
    }
    enviarSeTiver(c);

    c += F("<h3>📅 Ultimos 30 dias</h3>");
    int maxD = histTotalDias > HIST_DIAS ? HIST_DIAS : histTotalDias;
    if (maxD == 0) c += F("<div class='nf'>Sem historico ainda</div>");
    enviarSeTiver(c);
    for (int i = 0; i < maxD; i++) {
        RegistroDia d; const DiaPadroes* p = nullptr;
        if (!slotDiaValido(i, d, p)) continue;
        addf(c, "<a class='dia' href='/historico?dia=%d'><div class='cg'><div class='cr'>"
        "<span class='cn'><b>%02d/%02d/%04d</b>%s</span>"
        "<span class='cs' style='font-size:11px'><span style='color:#fdd835'>☀️%.0f</span> "
        "<span style='color:#4fc3f7'>🏠%.0f</span> "
        "<span style='color:#ce93d8'>🧩%d</span> ›</span></div></div></a>",
        i, d.dia, d.mes, d.ano, i == 0 ? " (hoje)" : "",
             d.totalPainelAh, d.totalCasaAh, p ? (int)p->n : 0);
        enviarSeTiver(c);
    }
    c += F("<div style='font-size:10px;color:#546e7a'>☀️ painel (Ah) · 🏠 casa (Ah) · 🧩 eventos fortes. Toque num dia para ver tudo.</div>");

    c += F("<h3>📊 Tempo Real (60s)</h3>");
    int total = histSnapFull ? HIST_SNAP_PONTOS : histSnapIdx;
    if (total < 2) { c += F("<div class='nf'>Aguardando...</div>"); }
    else {
        float maxC = 0.5f;
        for (int i = 0; i < total; i++) {
            int idx = histSnapFull ? (histSnapIdx + i) % HIST_SNAP_PONTOS : i;
            if (histCorrPainel[idx] > maxC) maxC = histCorrPainel[idx];
            if (histCorrCasa[idx]   > maxC) maxC = histCorrCasa[idx];
            if (fabsf(histCorrBat[idx]) > maxC) maxC = fabsf(histCorrBat[idx]);
        }
        addf(c, "<div style='height:80px;background:#111;border:1px solid #333;border-radius:4px'>"
                "<svg viewBox='0 0 %d 80' preserveAspectRatio='none' style='width:100%%;height:100%%'>", total);
        auto py = [&](float v)->float{ return 78.0f - (v / maxC) * 76.0f; };
        String pP = "M", pC = "M", pB = "M";
        for (int i = 0; i < total; i++) {
            int idx = histSnapFull ? (histSnapIdx + i) % HIST_SNAP_PONTOS : i;
            char pt[20];
            snprintf(pt, sizeof(pt), "%d,%.1f", i, py(histCorrPainel[idx])); if (i>0) pP += "L"; pP += pt;
            snprintf(pt, sizeof(pt), "%d,%.1f", i, py(histCorrCasa[idx]));   if (i>0) pC += "L"; pC += pt;
            snprintf(pt, sizeof(pt), "%d,%.1f", i, py(fabsf(histCorrBat[idx]))); if (i>0) pB += "L"; pB += pt;
        }
        c += "<path d='" + pP + "' fill='none' stroke='#fdd835' stroke-width='2'/>"
        "<path d='" + pC + "' fill='none' stroke='#4fc3f7' stroke-width='2'/>"
        "<path d='" + pB + "' fill='none' stroke='#ce93d8' stroke-width='1' stroke-dasharray='3,2'/></svg></div>";
        c += F("<div style='font-size:10px;color:#546e7a;margin-top:4px'>"
        "<span style='color:#fdd835'>━</span> Painel "
        "<span style='color:#4fc3f7;margin-left:8px'>━</span> Casa "
        "<span style='color:#ce93d8;margin-left:8px'>━</span> Banco</div>");
    }
    c += F("<script>setInterval(function(){location.reload();},30000);</script>");
    enviarSeTiver(c);
    paginaFim(true);
}

// ═══ BLOCO 40 — CONFIGURAÇÕES ═══
static bool apagarHistoricoCompleto() {
    for (uint16_t i = 0; i < HIST_DIAS; i++) {
        char ns[12];
        snprintf(ns, sizeof(ns), "rh%03d", i);
        prefs.begin(ns, false);
        prefs.clear();
        prefs.end();
        esp_task_wdt_reset();
    }
    prefs.begin("rrfs_cnt", false);  prefs.clear();  prefs.end();
    prefs.begin("rrfs_hidx", false); prefs.clear();  prefs.end();

    contadores = {0, 0, 0, 0};
    memset(&acum, 0, sizeof(AcumHora));
    acum.horaAtual  = 255;
    acum.ultimoAcum = 0;
    histIndiceAtual = 0;
    histTotalDias   = 0;
    memset(&histDiaAtual, 0, sizeof(RegistroDia));
    memset(histCorrPainel, 0, sizeof(histCorrPainel));
    memset(histCorrCasa,   0, sizeof(histCorrCasa));
    memset(histCorrBat,    0, sizeof(histCorrBat));
    histSnapIdx  = 0;
    histSnapFull = false;
    diaCache = 0;

    salvarIndiceHistorico();
    salvarContadores();

    padroesApagarTudo();
    ilumHistApagar();

    int sobrou = 0;
    for (uint16_t i = 0; i < HIST_DIAS; i++) {
        RegistroDia tmp;
        if (carregarDiaFlash(i, tmp)) sobrou++;
    }
    prefs.begin("rrfs_hidx", true);
    uint16_t totalFlash = prefs.getUShort("total", 0xFFFF);
    prefs.end();

    snprintf(tempBuf, sizeof(tempBuf), "Hist apagado: sobraram %d dia(s), total flash %u",
             sobrou, (unsigned)totalFlash);
    adicionarLog(tempBuf);
    logRAM();
    return (sobrou == 0 && totalFlash == 0);
}

void handleConfig() {
    if (!logado) { server.sendHeader("Location","/login"); server.send(302); return; }
    String msg="";
    if (server.method()==HTTP_POST) {
        String acao=server.arg("acao");
        if (acao=="senha") {
            prefs.begin("rrfs",true); String usr=prefs.getString("user",""); prefs.end();
            String pA=server.arg("pass_atual"),pN=server.arg("pass_nova"),pC=server.arg("pass_conf");
            if (!verificarLogin(usr,pA))  msg="<div class='er'>Senha atual incorreta</div>";
            else if (pN.length()<4)       msg="<div class='er'>Min 4 chars</div>";
            else if (pN!=pC)              msg="<div class='er'>Senhas nao conferem</div>";
            else { salvarCredenciais(usr,pN); adicionarLog("Senha alterada"); msg="<div class='ok'>✓ Alterada!</div>"; }
        } else if (acao=="fuso") {
            int fh=server.arg("fuso_h").toInt(), fm=server.arg("fuso_m").toInt();
            if (fh<-12||fh>14||fm<0||fm>59) msg="<div class='er'>Fuso invalido (-12 a +14 h, 0-59 min)</div>";
            else {
                cfgTempo.fusoHoras=fh; cfgTempo.fusoMinutos=fm;
                salvarConfigTempo();
                relogioAplicarFuso();
                adicionarLog("Fuso salvo");
                msg="<div class='ok'>✓ Fuso salvo!</div>";
            }
        } else if (acao=="hora_manual") {
            String dh = server.arg("dh");                 // AAAA-MM-DDTHH:MM
            bool ok = false;
            if (dh.length() >= 16)
                ok = relogioDefinirManual(dh.substring(0,4).toInt(), dh.substring(5,7).toInt(),
                                          dh.substring(8,10).toInt(), dh.substring(11,13).toInt(),
                                          dh.substring(14,16).toInt());
            msg = ok ? "<div class='ok'>✓ Data e hora ajustadas!</div>"
                     : "<div class='er'>Data/hora invalida</div>";
        } else if (acao=="ntp_agora") {
            if (WiFi.status()==WL_CONNECTED && !modoAP) {
                sincronizarNTP();
                msg = ntpReal ? "<div class='ok'>✓ Sincronizado pela internet!</div>"
                              : "<div class='wn'>Sem resposta do servidor NTP. O sistema segue tentando sozinho.</div>";
            } else msg = "<div class='wn'>Sem internet agora. Ajuste manualmente abaixo.</div>";
        } else if (acao=="reset_historico") {
            if (server.arg("confirmar")!="SIM") msg="<div class='er'>Confirmacao invalida</div>";
            else {
                bool ok = apagarHistoricoCompleto();
                msg = ok ? "<div class='ok'>✓ Historico e padroes apagados (confirmado na flash)!</div>"
                         : "<div class='er'>✗ Apagou na RAM, mas a flash ainda tem dados. Veja os logs.</div>";
            }
        }
    }

    paginaInicio("RRFS Energia - Config");
    String c=msg;

    struct tm t; bool tv = obterTempoAtual(t);
    char dhVal[20];
    if (tv) snprintf(dhVal,sizeof(dhVal),"%04d-%02d-%02dT%02d:%02d",t.tm_year+1900,t.tm_mon+1,t.tm_mday,t.tm_hour,t.tm_min);
    else    snprintf(dhVal,sizeof(dhVal),"2025-01-01T12:00");

    c+=F("<h3>📊 Sistema</h3><div class='sc'>"
         "<div id='cfg_sys' class='val' style='font-size:12px'>Carregando...</div>"
         "<div id='cfg_hora' class='sub'></div></div>"
         "<h3>⏰ Data e Hora</h3>");
    if (!tv)
        c+=F("<div class='wn' style='font-size:11px'>⚠️ Relogio ainda nao ajustado. Sem internet, informe a data e hora abaixo. "
             "O historico de energia so e gravado com o relogio ajustado.</div>");
    else if (ntpReal)
        c+=F("<div class='ok' style='font-size:11px'>✓ Sincronizado pela internet (NTP). Atualiza sozinho.</div>");
    else
        c+=F("<div class='nf' style='font-size:11px'>🕐 Relogio ajustado manualmente (sem internet). "
             "Quando a internet voltar, o sistema corrige a data e a hora automaticamente.</div>");

    c+=F("<form method='POST' action='/config'><input type='hidden' name='acao' value='hora_manual'>"
         "<label>Data e hora (usada enquanto nao houver internet):</label>");
    addf(c,"<input type='datetime-local' name='dh' required value='%s'>",dhVal);
    c+=F("<button type='submit' class='btn-g'>💾 Ajustar data e hora</button></form>"
         "<form method='POST' action='/config'><input type='hidden' name='acao' value='ntp_agora'>"
         "<button type='submit' class='btn-o btn-sm'>🌐 Sincronizar pela internet agora</button></form>"
         "<form method='POST' action='/config'><input type='hidden' name='acao' value='fuso'>"
         "<label>Fuso horario (h):</label>");
    addf(c,"<input type='number' name='fuso_h' min='-12' max='14' step='1' required value='%d'>",cfgTempo.fusoHoras);
    c+=F("<label>Minutos do fuso:</label>");
    addf(c,"<input type='number' name='fuso_m' min='0' max='59' step='1' value='%d'>",cfgTempo.fusoMinutos);
    c+=F("<button type='submit' class='btn-s btn-sm'>💾 Salvar fuso</button></form>");
    server.sendContent(c); c="";

    c+=F("<h3>🔐 Senha</h3>"
         "<form method='POST' action='/config'>"
         "<input type='hidden' name='acao' value='senha'>"
         "<label>Atual:</label><input type='password' name='pass_atual' required>"
         "<label>Nova:</label><input type='password' name='pass_nova' required>"
         "<label>Confirmar:</label><input type='password' name='pass_conf' required>"
         "<button type='submit' class='btn-o'>Alterar</button></form>"
         "<h3>🗑️ Limpar Historico e Padroes</h3>"
         "<form method='POST' action='/config' onsubmit='return confirm(\"Apagar historico e padroes?\")'>"
         "<input type='hidden' name='acao' value='reset_historico'>"
         "<input type='hidden' name='confirmar' value='SIM'>"
         "<button type='submit' class='btn-r'>Apagar</button></form>"
         "<h3>⚙️ Acoes</h3>"
         "<form method='GET' action='/logs-salvos'><button type='submit' class='btn-s btn-sm'>📋 Logs</button></form>"
         "<form method='GET' action='/bms'><button type='submit' class='btn-b btn-sm' style='margin-top:6px'>📡 BMS Bluetooth</button></form>"
         "<form method='GET' action='/setup-wifi'><button type='submit' class='btn-s btn-sm' style='margin-top:6px'>📶 WiFi</button></form>"
         "<form method='GET' action='/ota'><button type='submit' class='btn-o btn-sm' style='margin-top:6px'>🚀 OTA</button></form>"
         "<form method='GET' action='/logout'><button type='submit' class='btn-s btn-sm' style='margin-top:6px'>🚪 Logout</button></form>"
         "<form method='POST' action='/reiniciar'><button type='submit' class='btn-r btn-sm' style='margin-top:6px'>↻ Reiniciar</button></form>"
         "<script>"
         "function sT(id,t){var e=document.getElementById(id);if(e)e.innerHTML=t;}"
         "function aD(){var x=new XMLHttpRequest();"
         "x.onreadystatechange=function(){if(x.readyState==4&&x.status==200){"
         "try{var d=JSON.parse(x.responseText);"
         "sT('cfg_sys','v2.0 | RAM '+d.ram.toFixed(1)+'KB | Up '+d.uptime+'s | Banco '+d.nS+'S'+d.nP+'P | Cap '+d.cap_banco.toFixed(1)+'Ah'"
         "+(d.modo_teste?' | <span style=\"color:#ef6c00\">MODO TESTE</span>':''));"
         "sT('cfg_hora','⏰ '+d.data_hora);"
         "}catch(e){}}};x.open('GET','/dados',true);x.send();}"
         "setInterval(aD,5000);aD();</script>");
    server.sendContent(c);
    paginaFim(true);
}

// ═══ BLOCO 41 — LOGS (handlers) ═══
void handleLogs() {
    if (!logado) { server.send(403, "application/json", "[]"); return; }
    if (!logsCarregados) carregarLogsPersistentes();
    String json="[";
    bool primeiro=true;
    uint16_t inicio=totalLogs>50?totalLogs-50:0;
    for (uint16_t num=inicio;num<totalLogs;num++) {
        uint8_t idx=num%MAX_LOGS;
        if (logs[idx][0]=='\0') continue;
        if (!primeiro) json+=",";
        primeiro=false; json+="\"";
        for (int ch=0;logs[idx][ch]&&ch<LOG_MAX_LEN;ch++) {
            char cc=logs[idx][ch];
            if(cc=='"')      json+="\\\"";
            else if(cc=='\\')json+="\\\\";
            else if(cc=='\n')json+=" ";
            else if(cc=='\r')continue;
            else json+=cc;
        }
        json+="\"";
    }
    json+="]";
    server.send(200,"application/json",json);
}

void handleLogsSalvos() {
    if (!logado) { server.sendHeader("Location","/login"); server.send(302); return; }
    if (!logsCarregados) carregarLogsPersistentes();

    uint16_t total;
    portENTER_CRITICAL(&logMux);
    total = totalLogs;
    portEXIT_CRITICAL(&logMux);

    paginaInicio("RRFS Energia - Logs");
    String c = F("<h3>📋 Logs Salvos</h3>");
    c += "<div class='nf'>Total gerado: <b>" + String(total) +
         "</b> | ultimos " + String(MAX_LOGS) +
         " (mais novo primeiro) | <a href='/logs-txt' style='color:#90caf9'>baixar .txt</a></div>"
         "<div class='lbx' style='height:400px'>";
    server.sendContent(c);
    c = "";

    for (uint16_t k = 0; k < MAX_LOGS && k < total; k++) {
        uint32_t n   = (uint32_t)total - k;
        uint8_t  pos = (n - 1) % MAX_LOGS;
        char copia[LOG_MAX_LEN];
        portENTER_CRITICAL(&logMux);
        memcpy(copia, logs[pos], LOG_MAX_LEN);
        portEXIT_CRITICAL(&logMux);
        copia[LOG_MAX_LEN - 1] = '\0';
        if (copia[0] == '\0') continue;
        c += "<div class='ll'>";
        htmlEsc(copia, c);
        c += "</div>";
        if (c.length() > 800) { server.sendContent(c); c = ""; }
    }
    c += F("</div><form method='GET' action='/config'>"
           "<button type='submit' class='btn-s btn-sm' style='margin-top:8px'>← Voltar</button></form>");
    server.sendContent(c);
    paginaFim(true);
}

void handleLogsTxt() {
    if (!logado) { server.send(403, "text/plain", "403"); return; }
    if (!logsCarregados) carregarLogsPersistentes();

    uint16_t total;
    portENTER_CRITICAL(&logMux);
    total = totalLogs;
    portEXIT_CRITICAL(&logMux);

    server.sendHeader("Content-Disposition", "attachment; filename=rrfs_logs.txt");
    server.setContentLength(CONTENT_LENGTH_UNKNOWN);
    server.send(200, "text/plain; charset=utf-8", "");

    uint16_t qtd = (total > MAX_LOGS) ? MAX_LOGS : total;
    String c = "";
    for (uint16_t k = 0; k < qtd; k++) {
        uint32_t n   = (uint32_t)total - qtd + 1 + k;
        uint8_t  pos = (n - 1) % MAX_LOGS;
        char copia[LOG_MAX_LEN];
        portENTER_CRITICAL(&logMux);
        memcpy(copia, logs[pos], LOG_MAX_LEN);
        portEXIT_CRITICAL(&logMux);
        copia[LOG_MAX_LEN - 1] = '\0';
        if (copia[0] == '\0') continue;
        c += copia;
        c += "\n";
        if (c.length() > 800) { server.sendContent(c); c = ""; }
    }
    if (c.length()) server.sendContent(c);
    server.sendContent("");
}

// ═══ BLOCO 42 — APIs JSON: /plano /prevstat ═══
void handlePlano() {
    if (!logado) { server.send(403); return; }
    float vB = (dadosBanco.tensaoTotal > 1.0f) ? dadosBanco.tensaoTotal : 12.0f;
    bool analis = (plano.verPend != plano.verConf) ||
                  (plano.analisandoAte != 0 && (long)(plano.analisandoAte - millis()) > 0);

    float faltaAh = plano.margemAh - plano.sem.nivelMin;
    if (faltaAh < 0.0f) faltaAh = 0.0f;

    int   idxP  = getIndiceHoraAtual();
    float prevA = (previsao.valido && idxP >= 0) ? previsao.ahPrevisto[idxP] : 0.0f;

    int psT, pkT; float peT, ptT;
    padStatusAtual(psT, pkT, peT, ptT);
    float thr = fmaxf(PAD_MIN_THR_A, PAD_K_DEV * pad.dev);
    float pcA = (pkT > 0 && pkT <= padNCl) ? padCl[pkT - 1].cA   : 0.0f;
    float pcD = (pkT > 0 && pkT <= padNCl) ? padCl[pkT - 1].cDur : 0.0f;

    char buf[2300];
    snprintf(buf, sizeof(buf),
             "{\"est\":%d,\"sm\":%d,\"niv\":%d,\"bloq\":%s,\"analis\":%s,\"hist\":%s,\"vb\":%.2f,"
             "\"cons_a\":%.2f,\"lamp_a\":%.2f,\"margem\":%.1f,\"pico_h\":%d,\"pico_a\":%.2f,"
             "\"c_min\":%.1f,\"c_fh\":%d,\"c_fd\":%d,\"c_lh\":%d,\"c_ld\":%d,\"c_cons\":%.1f,\"c_ger\":%.1f,"
             "\"s_min\":%.1f,\"s_fh\":%d,\"s_fd\":%d,\"s_lh\":%d,\"s_ld\":%d,\"s_cons\":%.1f,\"s_ger\":%.1f,"
             "\"red_a\":%.2f,\"red_w\":%.0f,"
             "\"pad\":%s,\"pad_dias\":%d,\"pad_n\":%d,\"ev_rest\":%.1f,"
             "\"sobra\":%s,\"falta_ah\":%.1f,\"prev_a\":%.1f,\"soc\":%.0f,\"ip\":%.1f,\"ic\":%.1f,"
             "\"pad_h\":%d,\"pad_min\":%d,"
             "\"ps\":%d,\"pk\":%d,\"pe\":%.2f,\"pt\":%.0f,\"pbase\":%.2f,\"pdev\":%.2f,\"pthr\":%.2f,"
             "\"pcA\":%.2f,\"pcD\":%.0f,\"x_h\":%d,\"x_d\":%d}",
             plano.verConf, plano.semMotivo, (int)plano.nivelConf,
             tf(plano.lampBloqueada), tf(analis), tf(plano.usaHistorico), vB,
             plano.consBase, plano.lampA, plano.margemAh, plano.horaPico, plano.picoA,
             plano.com.nivelMin, plano.com.fimH, plano.com.fimD, plano.com.faltaH, plano.com.faltaD,
             plano.com.cons, plano.com.ger,
             plano.sem.nivelMin, plano.sem.fimH, plano.sem.fimD, plano.sem.faltaH, plano.sem.faltaD,
             plano.sem.cons, plano.sem.ger,
             plano.reducaoA, plano.reducaoW,
             tf(plano.usaPadroes), (int)padDias, (int)padNCl, plano.evRestAh,
             tf(plano.sobraSolar), faltaAh, prevA,
             dadosBMS.soc, sensores.correntePainel, sensores.correnteCasa,
             (int)padHorasCob, (int)PAD_MIN_HORAS_APR,
             psT, pkT, peT, ptT, pad.iniciado ? pad.base : 0.0f, pad.iniciado ? pad.dev : 0.0f, thr,
             pcA, pcD, plano.com.excH, plano.com.excD);
    server.send(200, "application/json", buf);
}

void handlePrevStat() {
    if (!logado) { server.send(403); return; }
    carregarEstatPrev();
    float acc = -1.0f, bias = 0.0f, hacc = -1.0f;
    if (estPrev.n >= 5 && estPrev.prev > 0.01f) {
        acc = 100.0f * (1.0f - estPrev.err / estPrev.prev);
        if (acc < 0.0f) acc = 0.0f;
        if (acc > 100.0f) acc = 100.0f;
        bias = 100.0f * estPrev.real / estPrev.prev;
    }
    if (estPrev.hN >= 2 && estPrev.hPrev > 0.01f) {
        hacc = 100.0f * (1.0f - estPrev.hErr / estPrev.hPrev);
        if (hacc < 0.0f) hacc = 0.0f;
        if (hacc > 100.0f) hacc = 100.0f;
    }
    float soma = 0;
    for (int m = 0; m < PREV_MODELOS; m++) if (previsao.modeloOk[m]) soma += estMod.peso[m];
    String mw = "[", mo = "[";
    for (int m = 0; m < PREV_MODELOS; m++) {
        if (m) { mw += ","; mo += ","; }
        mw += String((soma > 0 && previsao.modeloOk[m]) ? estMod.peso[m] / soma : 0.0f, 3);
        mo += previsao.modeloOk[m] ? "true" : "false";
    }
    mw += "]"; mo += "]";

    char buf[220];
    snprintf(buf, sizeof(buf),
             "{\"n\":%u,\"acc\":%.1f,\"bias\":%.0f,\"hn\":%u,\"hacc\":%.1f,"
             "\"h_real\":%.1f,\"h_prev\":%.1f,\"fator\":%.3f,\"mu\":%s,",
             (unsigned)estPrev.n, acc, bias, (unsigned)estPrev.hN, hacc,
             estPrev.hReal, estPrev.hPrev, cfgPrevisao.fatorCalib,
             tf(previsao.modoUnico));
    String j = String(buf) + "\"mw\":" + mw + ",\"mo\":" + mo + "}";
    server.send(200, "application/json", j);
}

// ═══ BLOCO 43 — UTILITÁRIOS (reiniciar, 404) ═══
void handleReiniciar() {
    if (!logado) { server.sendHeader("Location","/login"); server.send(302); return; }
    adicionarLog("Reinicio usuario");
    server.send(200,"text/html;charset=utf-8",
                gerarPagina("RRFS Energia - Reiniciando",F("<div class='ok'>✓ Reiniciando em 3s...</div>"),false));
    salvarLogsPendentes(true);
    padroesSalvarSeSujo(true);
    ilumHistSalvarSeSujo(true);
    salvarSaudeSeSujo(true);
    delay(3000);
    ESP.restart();
}

void handleNotFound() {
    String uri=server.uri();
    if (uri.indexOf("generate_204")>=0||uri.indexOf("gen_204")>=0||
        uri.indexOf("hotspot")>=0||uri.indexOf("ncsi.txt")>=0||
        uri.indexOf("connecttest")>=0) {
        if (modoAP) { server.sendHeader("Location","http://10.0.0.1/"); server.send(302,"text/plain",""); }
        else server.send(204,"text/plain","");
        return;
    }
    if (uri=="/favicon.ico") { server.send(204); return; }
    if (modoAP) { server.sendHeader("Location","http://10.0.0.1/"); server.send(302); }
    else server.send(404,"text/plain","404");
}

// ═══ BLOCO 44 — OTA ═══
void handleOTA() {
    if (!logado) { server.sendHeader("Location","/login"); server.send(302); return; }

    paginaInicio("RRFS Energia - OTA");

    server.sendContent(F("<h3>🚀 Atualizar Firmware</h3>"
    "<div class='nf'>Envie o arquivo <b>.ino.bin</b> "
    "(Sketch → Exportar binario compilado). "
    "NAO use <i>bootloader</i>, <i>merged</i> ou <i>partitions</i>.<br>"
    "Feche outras abas. O Bluetooth sera desligado.</div>"
    "<form id='fOTA'>"
    "<input type='file' id='fArq' name='firmware' accept='.bin' required "
    "style='background:#111;border:1px solid #444;border-radius:4px;padding:8px;"
    "color:#e0e0e0;width:100%;box-sizing:border-box'>"
    "<div id='prog' style='display:none;margin-top:8px'>"
    "<div class='bb'><div class='bv' id='pBar' style='width:0%;background:#0277bd'>0%</div></div>"
    "<div style='text-align:center;font-size:12px;color:#78909c;margin-top:4px' id='pTxt'>Preparando...</div></div>"
    "<button type='submit' class='btn-o' style='margin-top:10px' id='btnOTA'>🚀 Enviar</button></form>"
    "<form method='GET' action='/config'>"
    "<button type='submit' class='btn-s btn-sm' style='margin-top:6px'>← Voltar</button></form>"));

    server.sendContent(F(R"JS(<script>
var verAntes='';
function $(i){return document.getElementById(i);}
function st(t,cor,bar){$('pTxt').textContent=t;$('pTxt').style.color=cor||'#78909c';if(bar)$('pBar').style.background=bar;}
function falha(t){st(t,'#ef9a9a','#c62828');$('btnOTA').disabled=false;}
function sucesso(){
 $('pBar').style.width='100%';$('pBar').textContent='100%';
 st('✓ Atualizado! Reiniciado.','#a5d6a7','#2e7d32');
 setTimeout(function(){location.href='/';},4000);
}
function get(url,cb,to){
 var x=new XMLHttpRequest();x.timeout=to||3000;
 x.onreadystatechange=function(){if(x.readyState==4)cb(x.status,x.responseText);};
 x.open('GET',url,true);x.send();
}
function conferir(n){
 get('/ota-versao',function(s,t){
  if(s==200&&verAntes&&t!==verAntes){sucesso();return;}
  if(n<=0){falha(s==200?'A versao nao mudou: atualizacao falhou. Compile de novo.':
   'Sem resposta do sistema. Aguarde 1 minuto.');return;}
  setTimeout(function(){conferir(n-1);},2000);
 },3000);
}
function enviar(f){
 var fd=new FormData();fd.append('firmware',f);
 var x=new XMLHttpRequest();
 st('Enviando...','#78909c','#0277bd');
 x.upload.onprogress=function(e){
  if(e.lengthComputable){var p=Math.round(e.loaded/e.total*100);
   $('pBar').style.width=p+'%';$('pBar').textContent=p+'%';
   if(p>=100)st('Gravando...');}
 };
 x.onreadystatechange=function(){
  if(x.readyState!=4)return;
  if(x.status==200||x.status==0){st('Conferindo reinicio...','#ffe0b2');conferir(30);}
  else falha('Erro '+x.status+': falhou.');
 };
 x.open('POST','/ota-upload?size='+f.size,true);x.send(fd);
}
function esperar(f,n){
 get('/ota-estado',function(s,t){
  if(s==200&&t.indexOf('true')>=0){enviar(f);return;}
  if(n<=0){falha('A preparacao demorou. Reinicie o ESP32.');return;}
  setTimeout(function(){esperar(f,n-1);},700);
 },3000);
}
$('fOTA').onsubmit=function(e){
 e.preventDefault();
 var f=$('fArq').files[0];
 if(!f||!f.name.endsWith('.bin')){alert('Selecione um arquivo .bin');return;}
 if(/bootloader|merged|partitions/i.test(f.name)){alert('Arquivo errado. Use o .ino.bin');return;}
 $('prog').style.display='block';$('btnOTA').disabled=true;
 st('Preparando (desligando o Bluetooth)...','#ffe0b2','#0277bd');
 get('/ota-versao',function(s,t){
  verAntes=(s==200)?t:'';
  get('/ota-prep',function(s2){
   if(s2!=200){falha('Falha ao preparar: '+s2);return;}
   esperar(f,40);
  },5000);
 },3000);
};
</script>)JS"));

    server.sendContent(F("</div></body></html>"));
    server.sendContent("");
}

void otaPrepararBLE() {
    otaPrepSolicitado = false;
    adicionarLog("OTA: liberando BLE");

    otaAtivo          = true;
    otaOk             = false;
    otaErro           = false;
    otaUploadIniciado = false;
    tOtaUltimo        = millis();

    padroesSalvarSeSujo(true);
    ilumHistSalvarSeSujo(true);
    salvarSaudeSeSujo(true);

    if (bleClient && bleClient->isConnected()) bleClient->disconnect();

    unsigned long t0 = millis();
    while (millis() - t0 < 800UL) {
        esp_task_wdt_reset();
        server.handleClient();
        delay(20);
    }

    desconectarBMS();
    if (bleIniciado) {
        BLEDevice::deinit(true);
        bleIniciado = false;
    }
    bleClient      = nullptr;
    bleScan        = nullptr;
    bleDispositivo = nullptr;

    WiFi.setSleep(false);

    snprintf(tempBuf, sizeof(tempBuf), "OTA pronta RAM %.0fK", esp_get_free_heap_size() / 1024.0f);
    adicionarLog(tempBuf);

    tOtaUltimo = millis();
    otaPronto  = true;
}

void handleOTAPrep() {
    if (!logado) { server.send(403, "application/json", "{\"ok\":false}"); return; }
    if (!otaAtivo) otaPrepSolicitado = true;
    server.send(200, "application/json", "{\"ok\":true}");
}

void handleOTAEstado() {
    if (!logado) { server.send(403, "application/json", "{\"pronto\":false}"); return; }
    server.send(200, "application/json", otaPronto ? "{\"pronto\":true}" : "{\"pronto\":false}");
}

void handleOTAVersao() {
    server.send(200, "text/plain", String(__DATE__) + " " + String(__TIME__));
}

void handleOTAUpload() {
    if (!logado) return;
    HTTPUpload& up = server.upload();
    char b[72];

    if (up.status == UPLOAD_FILE_START) {
        String fn = up.filename; fn.toLowerCase();
        if (!otaAtivo || !otaPronto) {
            adicionarLog("OTA: sem preparacao");
            otaErro = true;
            return;
        }
        if (fn.indexOf("bootloader") >= 0 || fn.indexOf("merged") >= 0 ||
            fn.indexOf("partitions") >= 0) {
            adicionarLog("OTA: arquivo errado");
            otaErro = true;
            return;
        }
        otaUploadIniciado = true;
        tOtaUltimo = millis();
        size_t sz = (size_t)server.arg("size").toInt();
        snprintf(b, sizeof(b), "OTA inicio %uB", (unsigned)sz);
        adicionarLog(b);
        esp_task_wdt_reset();
        if (!Update.begin(sz > 0 ? sz : UPDATE_SIZE_UNKNOWN)) {
            snprintf(b, sizeof(b), "OTA ERRO begin %d", (int)Update.getError());
            adicionarLog(b);
            otaErro = true;
        }

    } else if (up.status == UPLOAD_FILE_WRITE) {
        if (!otaAtivo || otaErro) return;
        esp_task_wdt_reset();
        tOtaUltimo = millis();
        if (Update.write(up.buf, up.currentSize) != up.currentSize) {
            snprintf(b, sizeof(b), "OTA ERRO write %d", (int)Update.getError());
            adicionarLog(b);
            otaErro = true;
            Update.abort();
        }

    } else if (up.status == UPLOAD_FILE_END) {
        if (!otaAtivo || otaErro) return;
        esp_task_wdt_reset();
        if (Update.end(true)) {
            otaOk = true;
            adicionarLog("OTA OK");
        } else {
            snprintf(b, sizeof(b), "OTA ERRO end %d", (int)Update.getError());
            adicionarLog(b);
            otaErro = true;
        }

    } else if (up.status == UPLOAD_FILE_ABORTED) {
        adicionarLog("OTA abortada");
        Update.abort();
        otaErro = true;
    }
}

void handleOTAFim() {
    if (!logado) { server.send(403, "text/plain", "ERRO"); return; }

    if (otaOk && !otaErro) {
        server.sendHeader("Connection", "close");
        server.send(200, "text/plain", "OK");
        salvarLogsPendentes(true);
        delay(1500);
        ESP.restart();
    } else {
        otaErro = true;
        server.send(500, "text/plain", "ERRO");
    }
}

// ═══ BLOCO 45 — SENSORES (página + calibração automática) ═══
// GET /sensores?json=1 devolve a qualidade do sensor do painel (usado pela propria pagina)
void handleSensores() {
    if (!logado) { server.sendHeader("Location","/login"); server.send(302); return; }

    if (server.hasArg("json")) {
        int q = (painelRuidoA < 0.25f) ? 0 : (painelRuidoA < 0.70f) ? 1 : 2;
        char b[200];
        snprintf(b, sizeof(b), "{\"mv\":%.1f,\"ruido_mv\":%.1f,\"ruido_a\":%.2f,\"q\":%d,\"off\":%d,\"sens\":%.1f}",
                 painelMvMedia, fPnl.ruidoMv, painelRuidoA, q, calibPainel.offsetMV, calibPainel.sensMvA);
        server.send(200, "application/json", b);
        return;
    }

    paginaInicio("RRFS Energia - Sensores");
    String c;
    c+=F("<div class='nf' style='font-size:11px'>"
         "Corrente do banco via BMS BLE × nP | Casa = Painel - Banco</div>"
         "<h3>🔍 Leituras ao Vivo</h3>"
         "<div class='sc'><div class='lbl'>☀️ Painel Solar (GPIO34)</div>"
         "<div id='sv_p_corr' class='val'>--</div>"
         "<div id='sv_p_pot' style='font-size:13px;color:#78909c'>--</div>"
         "<div id='sv_p_sub' class='sub'>--</div>"
         "<div id='sv_p_q' class='sub' style='margin-top:4px'>--</div></div>"
         "<div class='bms-card'><div class='bms-title'>🔋 Banco Baterias (BMS BLE)</div>"
         "<div class='grid3'>"
         "<div style='text-align:center'><div style='font-size:9px;color:#7b1fa2'>I banco</div>"
         "<div id='sv_b_corr' class='bms-val'>--</div><div id='sv_b_dir' class='bms-sub'>--</div></div>"
         "<div style='text-align:center'><div style='font-size:9px;color:#7b1fa2'>V banco</div>"
         "<div id='sv_b_v' class='bms-val'>--</div><div class='bms-sub'>V</div></div>"
         "<div style='text-align:center'><div style='font-size:9px;color:#7b1fa2'>Capacidade</div>"
         "<div id='sv_b_cap' class='bms-val'>--</div><div class='bms-sub'>Ah</div></div></div>"
         "<div class='grid3' style='margin-top:6px'>"
         "<div style='text-align:center'><div style='font-size:9px;color:#7b1fa2'>SOC</div>"
         "<div id='sv_b_soc' class='bms-val'>--</div><div class='bms-sub'>%</div></div>"
         "<div style='text-align:center'><div style='font-size:9px;color:#7b1fa2'>Ciclos</div>"
         "<div id='sv_b_ciclos' class='bms-val'>--</div></div>"
         "<div style='text-align:center'><div style='font-size:9px;color:#7b1fa2'>BLE</div>"
         "<div id='sv_b_ble' class='bms-val' style='font-size:12px'>--</div></div></div></div>"
         "<div class='sc'><div class='lbl'>🏠 Casa (calculada)</div>"
         "<div id='sv_c_corr' class='val'>--</div>"
         "<div id='sv_c_pot' style='font-size:13px;color:#78909c'>--</div>"
         "<div class='sub'>= Painel - Banco</div></div>"
         "<h3>☀️ Calibrar Sensor do Painel (automatico)</h3>"
         "<div class='wn' style='font-size:11px;line-height:1.6;text-align:left'>"
         "⚠️ <b>O inversor sera DESLIGADO</b> durante a calibracao (e tambem claridade, jardim e fonte), para que so o "
         "controlador de carga e a bateria fiquem ativos. A casa fica sem energia do inversor e o <b>WiFi pode cair</b> "
         "(o roteador depende dele).<br>"
         "O sistema faz tudo sozinho: calibra, confirma por 30 s, <b>salva</b> e <b>religa o inversor e as cargas</b>. "
         "Dura em geral 1 a 3 min (maximo 15 min). Depois que o roteador voltar, reabra esta pagina para ver o resultado.<br>"
         "So funciona entre 8h e 16h, com sol e BMS conectada.</div>");
    server.sendContent(c); c = "";

    // ultimo resultado salvo na flash
    CalResultado r; calResultadoCarregar(r);
    c += F("<div class='sc'><div class='lbl'>📋 Ultima calibracao</div>");
    if (!r.existe) {
        c += F("<div class='sub'>Nenhuma calibracao automatica realizada ainda.</div>");
    } else {
        char dt[24] = "data desconhecida";
        if (r.ts >= RELOGIO_EPOCH_MIN) {
            time_t tt = (time_t)r.ts; struct tm tl; localtime_r(&tt, &tl);
            snprintf(dt, sizeof(dt), "%02d/%02d/%04d %02d:%02d", tl.tm_mday, tl.tm_mon+1, tl.tm_year+1900, tl.tm_hour, tl.tm_min);
        }
        addf(c, "<div class='val' style='font-size:14px;color:%s'>%s</div>"
                "<div class='sub'>%s | erro %.2f A | offset %d mV | ruido %.2f A</div>"
                "<div class='sub'>%s</div>",
             r.ok ? "#43a047" : "#ef5350", r.ok ? "✓ Calibrado e confirmado" : "✗ Nao calibrou",
             dt, r.err, r.off, r.ruido, r.msg);
    }
    c += F("</div>");
    server.sendContent(c); c = "";

    htmlCalibUI(c, false);
    c += F("<script>"
           "var _calBtn=calBtn;"
           "calBtn=function(){"
           "if(_st>=1&&_st<=3){_calBtn();return;}"
           "if(confirm('O inversor sera DESLIGADO e o WiFi pode cair. O sistema calibra sozinho e religa tudo (1 a 3 min). Continuar?'))_calBtn();"
           "};</script>");
    server.sendContent(c); c = "";

    c+=F("<script>"
    "function sT(id,t){var e=document.getElementById(id);if(e)e.innerHTML=t;}"
    "function atualizarSens(d){"
    "var cP=d.ip>0.5?'#fdd835':'#455a64';"
    "sT('sv_p_corr','<span style=\"color:'+cP+'\">'+d.ip.toFixed(2)+'A</span>');"
    "sT('sv_p_pot',Math.round(d.wp)+'W');"
    "var cI=d.ib>0.2?'#43a047':d.ib<-0.2?'#ef6c00':'#fdd835';"
    "sT('sv_b_corr','<span style=\"color:'+cI+'\">'+Math.abs(d.ib).toFixed(2)+'A</span>');"
    "var dS=d.ib>0.2?'↑ Carg':d.ib<-0.2?'↓ Desc':'↔ Parado';"
    "sT('sv_b_dir','<span style=\"color:'+cI+'\">'+dS+'</span>');"
    "sT('sv_b_v',d.v_banco.toFixed(2));sT('sv_b_cap',d.cap_banco.toFixed(2));"
    "var cS=d.soc>=50?'#43a047':d.soc>=25?'#ef6c00':'#c62828';"
    "sT('sv_b_soc','<span style=\"color:'+cS+'\">'+d.soc.toFixed(0)+'</span>');"
    "sT('sv_b_ciclos',d.ciclos);"
    "var cBLE=d.bms_valido&&d.bms_t_seg<15?'#a5d6a7':'#ef9a9a';"
    "sT('sv_b_ble','<span style=\"color:'+cBLE+'\">'+d.ble_str+'</span>');"
    "sT('sv_c_corr',d.ic.toFixed(2)+'A');sT('sv_c_pot',Math.round(d.wc)+'W');}"
    "function aD(){var x=new XMLHttpRequest();"
    "x.onreadystatechange=function(){if(x.readyState==4&&x.status==200){"
    "try{atualizarSens(JSON.parse(x.responseText));}catch(e){}}};"
    "x.open('GET','/dados',true);x.send();}"
    "function aQ(){var x=new XMLHttpRequest();"
    "x.onreadystatechange=function(){if(x.readyState==4&&x.status==200){try{"
    "var d=JSON.parse(x.responseText);"
    "var nm=['Boa','Regular (sinal com ruido)','Ruim (sensor possivelmente danificado)'],cor=['#43a047','#ef6c00','#ef5350'];"
    "sT('sv_p_sub',d.mv.toFixed(1)+' mV (media movel) | Off:'+d.off+' | S:'+d.sens.toFixed(1));"
    "sT('sv_p_q','Qualidade do sensor: <b style=\"color:'+cor[d.q]+'\">'+nm[d.q]+'</b> | ruido ±'+d.ruido_a.toFixed(2)+' A ('+d.ruido_mv.toFixed(1)+' mV)'"
    "+(d.q>0?'<br>A leitura usa media movel de 12 s para estabilizar.':''));"
    "}catch(e){}}};x.open('GET','/sensores?json=1',true);x.send();}"
    "setInterval(aD,2000);setInterval(aQ,3000);aD();aQ();</script>");
    server.sendContent(c);
    paginaFim(true);
}

// ═══ BLOCO 45B — SAÚDE DA BATERIA (API + página) ═══
void handleSaudeDados() {
    if (!logado) { server.send(403); return; }
    float pct = 0, capMed = 0, tend = 0, ri = 0;
    bool capOk  = saudeCapPct(pct, capMed);
    bool tendOk = saudeTendencia(tend);
    bool riOk   = saudeRiAtual(ri);
    bool baseOk = saude.riBaseOk && saude.riBase > 0.01f;
    float ratio = (riOk && baseOk) ? ri / saude.riBase : 0.0f;

    int lc = capOk ? saudeLvCap(pct) : -1;
    int lr = (riOk && baseOk) ? saudeLvRi(ratio) : -1;
    int lg = (lc > lr) ? lc : lr;

    char buf[900];
    snprintf(buf, sizeof(buf),
             "{\"cap_ok\":%s,\"soh\":%.1f,\"cap_med\":%.1f,\"cap_nom\":%.1f,\"n_cap\":%d,"
             "\"tend_ok\":%s,\"tend\":%.2f,"
             "\"jan\":%s,\"jan_ini\":%d,\"jan_soc\":%d,\"jan_ah\":%.2f,"
             "\"ri_ok\":%s,\"ri\":%.1f,\"ri_base_ok\":%s,\"ri_base\":%.1f,\"ri_ratio\":%.2f,\"ri_n\":%d,"
             "\"lc\":%d,\"lr\":%d,\"lg\":%d,\"c_txt\":\"%s\",\"r_txt\":\"%s\",\"g_txt\":\"%s\"}",
             tf(capOk), pct, capMed, saudeNominal(), (int)saude.nCap,
             tf(tendOk), tend,
             tf(saudeR.janAtiva), saudeR.socIni, saudeR.socAnt, saudeR.ahNet,
             tf(riOk), ri, tf(baseOk), saude.riBase, ratio, (int)saude.riN,
             lc, lr, lg,
             lc >= 0 ? SAUDE_TXT_CAP[lc] : "-",
             lr >= 0 ? SAUDE_TXT_RI[lr] : "-",
             lg >= 0 ? SAUDE_TXT_GERAL[lg] : "-");
    server.send(200, "application/json", buf);
}

void handleSaudeBateria() {
    if (!logado) { server.sendHeader("Location","/login"); server.send(302); return; }
    String msg = "";

    if (server.method() == HTTP_POST) {
        String acao = server.arg("acao");
        if (acao == "nominal") {
            String s = server.arg("nom"); s.trim(); s.replace(',', '.');
            float v = s.toFloat();
            if (s.length() == 0 || v < 0.0f || v > 2000.0f) {
                msg = "<div class='er'>Capacidade: 0 a 2000 Ah (0 = usar a do BMS)</div>";
            } else {
                saude.nomManual = v;
                saudeR.janAtiva = false;
                saudeR.sujo = true; salvarSaudeSeSujo(true);
                msg = "<div class='ok'>✓ Capacidade nominal salva</div>";
            }
        } else if (acao == "reset_ri") {
            saude.riBaseOk = false; saude.riBase = 0; saude.riN = 0; saude.riIdx = 0; saude.riTotal = 0;
            memset(saude.riRing, 0, sizeof(saude.riRing));
            saudeR.estRi = 0; saudeR.nFr = 0;
            saudeR.sujo = true; salvarSaudeSeSujo(true);
            adicionarLog("Saude: referencia de R reiniciada");
            msg = "<div class='ok'>✓ Nova referencia de resistencia sera medida</div>";
        } else if (acao == "reset_saude") {
            float nm = saude.nomManual;
            memset(&saude, 0, sizeof(saude));
            saude.ver = 1; saude.nomManual = nm;
            saudeR.janAtiva = false; saudeR.estRi = 0; saudeR.nFr = 0; saudeR.socAnt = -1;
            saudeR.sujo = true; salvarSaudeSeSujo(true);
            adicionarLog("Saude: tudo zerado");
            msg = "<div class='ok'>✓ Medidas de saude apagadas</div>";
        }
    }

    paginaInicio("RRFS Energia - Saude da Bateria");
    String c = msg;

    float pct = 0, capMed = 0, tend = 0, ri = 0;
    bool capOk  = saudeCapPct(pct, capMed);
    bool tendOk = saudeTendencia(tend);
    bool riOk   = saudeRiAtual(ri);
    bool baseOk = saude.riBaseOk && saude.riBase > 0.01f;
    float ratio = (riOk && baseOk) ? ri / saude.riBase : 0.0f;
    float nom   = saudeNominal();
    int lc = capOk ? saudeLvCap(pct) : -1;
    int lr = (riOk && baseOk) ? saudeLvRi(ratio) : -1;
    int lg = (lc > lr) ? lc : lr;
    static const char* const COR[4] = {"#43a047", "#9ccc65", "#ef6c00", "#ef5350"};

    c += F("<h3>🩺 Saude da Bateria</h3>");
    if (lg >= 0)
        addf(c, "<div class='pd' style='border-color:%s'><div class='dt' style='color:%s'>Estado geral</div>"
        "<div class='dv' style='color:%s'>%s</div>"
        "<div class='ds'>Vale o pior entre capacidade e resistencia interna.</div></div>",
        COR[lg], COR[lg], COR[lg], SAUDE_TXT_GERAL[lg]);
    else
        c += F("<div class='nf'>🔎 Coletando dados. A resistencia aparece na primeira variacao forte de corrente "
        "e a capacidade apos duas janelas de 20% de SOC.</div>");

    c += F("<h3>⚡ Resistencia interna (indicador principal)</h3>");
    if (riOk) {
        char sBase[16] = "--", sRatio[16] = "--";
        if (baseOk) { snprintf(sBase, sizeof(sBase), "%.1f", saude.riBase); snprintf(sRatio, sizeof(sRatio), "%.2fx", ratio); }
        addf(c, "<div class='grid3'>"
        "<div class='sc' style='text-align:center'><div class='lbl'>Atual</div><div class='val' style='color:%s'>%.1f mΩ</div></div>"
        "<div class='sc' style='text-align:center'><div class='lbl'>Referencia</div><div class='val'>%s</div></div>"
        "<div class='sc' style='text-align:center'><div class='lbl'>Variacao</div><div class='val' style='color:%s'>%s</div></div></div>",
        lr >= 0 ? COR[lr] : "#e0e0e0", ri, sBase, lr >= 0 ? COR[lr] : "#e0e0e0", sRatio);
        if (lr >= 0)
            addf(c, "<div class='nf' style='font-size:11px'>Situacao: <b>%s</b> | %u medida(s) no total</div>",
                 SAUDE_TXT_RI[lr], (unsigned)saude.riTotal);
        else
            addf(c, "<div class='nf' style='font-size:11px'>Medindo a referencia: %d de %d amostras.</div>",
                 (int)saude.riN, SAUDE_N_RI);
    } else {
        c += F("<div class='nf'>Nenhuma medida ainda. Ela acontece sozinha quando a corrente da bateria "
        "muda de forma brusca (>= 8 A), por exemplo ao ligar um equipamento forte (forno, compressor).</div>");
    }
    enviarSeTiver(c);

    if (saude.nDia >= 2) {
        float mn = 1e9f, mx = 0.0f;
        for (int i = 0; i < saude.nDia; i++) {
            if (saude.dia[i].mohm < mn) mn = saude.dia[i].mohm;
            if (saude.dia[i].mohm > mx) mx = saude.dia[i].mohm;
        }
        float span = (mx - mn < 0.5f) ? 0.5f : (mx - mn);
        c += F("<div style='height:70px;background:#111;border:1px solid #333;border-radius:4px'>"
        "<svg viewBox='0 0 300 60' preserveAspectRatio='none' style='width:100%;height:100%'>"
        "<path fill='none' stroke='#4db6ac' stroke-width='2' d='M");
        for (int i = 0; i < saude.nDia; i++) {
            char pt[24];
            float x = i * (300.0f / (saude.nDia - 1));
            float y = 55.0f - (saude.dia[i].mohm - mn) / span * 48.0f;
            snprintf(pt, sizeof(pt), "%s%.1f,%.1f", i ? "L" : "", x, y);
            c += pt;
        }
        addf(c, "'/></svg></div><div style='font-size:10px;color:#546e7a'>Resistencia por dia (%.1f a %.1f mΩ)</div>", mn, mx);

        c += F("<div style='overflow-x:auto'><table class='tb'><tr><th>Dia</th><th>R (mΩ)</th><th>vs ref.</th></tr>");
        int ini = (saude.nDia > 14) ? saude.nDia - 14 : 0;
        for (int i = saude.nDia - 1; i >= ini; i--) {
            const RiDia& d = saude.dia[i];
            char rel[12] = "--";
            if (baseOk) snprintf(rel, sizeof(rel), "%.2fx", d.mohm / saude.riBase);
            addf(c, "<tr><td>%02u/%02u</td><td>%.1f</td><td>%s</td></tr>", d.dia, d.mes, d.mohm, rel);
        }
        c += F("</table></div>");
    }
    enviarSeTiver(c);

    c += F("<h3>🔋 Capacidade (contador do BMS)</h3>");
    if (capOk) {
        char sTend[20] = "--";
        if (tendOk) snprintf(sTend, sizeof(sTend), "%.1f%%/mes", tend);
        addf(c, "<div class='grid3'>"
        "<div class='sc' style='text-align:center'><div class='lbl'>Medida</div><div class='val' style='color:%s'>%.0f%%</div></div>"
        "<div class='sc' style='text-align:center'><div class='lbl'>Ah</div><div class='val'>%.0f</div><div class='sub'>de %.0f nominal</div></div>"
        "<div class='sc' style='text-align:center'><div class='lbl'>Tendencia</div><div class='val'>%s</div></div></div>",
        COR[lc], pct, capMed, nom, sTend);
        addf(c, "<div class='nf' style='font-size:11px'>Situacao: <b>%s</b>. A tendencia so aparece com 4+ medidas "
        "e 14+ dias de intervalo.</div>", SAUDE_TXT_CAP[lc]);
    } else {
        addf(c, "<div class='nf'>Sem medidas suficientes (%d de 2). Uma medida precisa de uma variacao de 20%% "
        "de SOC entre 10%% e 96%%, com o BMS sem falhas de leitura.</div>", (int)saude.nCap);
    }
    if (saudeR.janAtiva)
        addf(c, "<div class='wn' style='font-size:11px'>📏 Medindo agora: SOC %d%% → %d%% | %.2f Ah liquidos</div>",
             saudeR.socIni, saudeR.socAnt, saudeR.ahNet);

    if (saude.nCap > 0) {
        c += F("<div style='overflow-x:auto'><table class='tb'><tr><th>Dia</th><th>Janela</th><th>Cap (Ah)</th><th>SOH</th></tr>");
        for (int i = saude.nCap - 1; i >= 0; i--) {
            const CapMed& m = saude.cap[i];
            addf(c, "<tr><td>%02u/%02u</td><td>%d%%</td><td>%.1f</td><td>%.0f%%</td></tr>",
                 m.dia, m.mes, (int)m.delta, m.cap, m.nom > 1.0f ? 100.0f * m.cap / m.nom : 0.0f);
        }
        c += F("</table></div>");
    }
    enviarSeTiver(c);

    c += F("<h3>ℹ️ Como ler</h3><div class='nf' style='font-size:11px;line-height:1.6'>"
    "<b>Resistencia interna:</b> mede o quanto a tensao cai quando a corrente salta. Sobe conforme as celulas "
    "envelhecem. A referencia e a mediana das 8 primeiras medidas (a bateria ja pode ter algum desgaste "
    "quando a medicao comecou). Mais de 1,3x a referencia merece atencao.<br>"
    "<b>Capacidade:</b> o SOC do BMS e um contador de Ah contra a capacidade programada nele. "
    "Por isso este valor mostra se BMS e sensor estao coerentes, e <b>nao</b> prova que as celulas estao novas.<br>"
    "A resistencia varia com temperatura e SOC; o BMS nao informa temperatura neste firmware. "
    "Use sempre a <b>tendencia</b>, nao um valor isolado.</div>"
    "<h3>⚙️ Ajustes</h3>"
    "<form method='POST' action='/saude'><input type='hidden' name='acao' value='nominal'>"
    "<label>Capacidade nominal do banco (Ah) — 0 = usar a do BMS:</label>");
    addf(c, "<input type='text' inputmode='decimal' name='nom' value='%.0f'>", saude.nomManual);
    c += F("<button type='submit' class='btn-g btn-sm'>💾 Salvar</button></form>"
    "<form method='POST' action='/saude' style='margin-top:6px' onsubmit='return confirm(\"Medir nova referencia de resistencia?\")'>"
    "<input type='hidden' name='acao' value='reset_ri'>"
    "<button type='submit' class='btn-o btn-sm'>↻ Nova referencia de resistencia</button></form>"
    "<form method='POST' action='/saude' style='margin-top:6px' onsubmit='return confirm(\"Apagar todas as medidas de saude?\")'>"
    "<input type='hidden' name='acao' value='reset_saude'>"
    "<button type='submit' class='btn-r btn-sm'>🗑 Apagar medidas</button></form>"
    "<script>setInterval(function(){location.reload();},30000);</script>");
    enviarSeTiver(c);
    paginaFim(true);
}

// ═══ BLOCO 46 — ROTAS WEB ═══
void configurarRotas() {
    static const char* hdrs[] = {"Cookie"};
    server.collectHeaders(hdrs, 1);

    server.on("/",            HTTP_GET,  handleRoot);
    server.on("/dados",       HTTP_GET,  handleDados);
    server.on("/bateria",     HTTP_ANY,  handleBateria);
    server.on("/controle",    HTTP_ANY,  handleControle);
    server.on("/sensores",    HTTP_ANY,  handleSensores);
    server.on("/bms",         HTTP_ANY,  handleBMS);
    server.on("/config",      HTTP_ANY,  handleConfig);
    server.on("/historico",   HTTP_ANY,  handleHistorico);    // ?dia=N = detalhe do dia
    server.on("/previsao",    HTTP_ANY,  handlePrevisao);
    server.on("/logs",        HTTP_GET,  handleLogs);
    server.on("/logs-salvos", HTTP_GET,  handleLogsSalvos);
    server.on("/logs-txt",    HTTP_GET,  handleLogsTxt);
    server.on("/login",       HTTP_ANY,  handleLogin);
    server.on("/logout",      HTTP_GET,  handleLogout);
    server.on("/setup-login", HTTP_ANY,  handleSetupLogin);
    server.on("/setup-bms",   HTTP_ANY,  handleSetupBMS);
    server.on("/setup-banco", HTTP_ANY,  handleSetupBanco);
    server.on("/setup-calib", HTTP_ANY,  handleSetupCalib);
    server.on("/setup-reles", HTTP_ANY,  handleSetupReles);
    server.on("/setup-wifi",  HTTP_ANY,  handleSetupWifi);
    server.on("/calib-status",HTTP_GET,  handleCalibStatus);
    server.on("/calib-ctl",   HTTP_POST, handleCalibCtl);
    server.on("/rele-teste",  HTTP_POST, handleReleTeste);
    server.on("/reiniciar",   HTTP_POST, handleReiniciar);
    server.on("/ota",         HTTP_GET,  handleOTA);
    server.on("/ota-upload",  HTTP_POST, handleOTAFim, handleOTAUpload);
    server.on("/ota-prep",    HTTP_GET,  handleOTAPrep);
    server.on("/ota-estado",  HTTP_GET,  handleOTAEstado);
    server.on("/ota-versao",  HTTP_GET,  handleOTAVersao);
    server.on("/bms-scan",    HTTP_GET,  handleBMSScan);
    server.on("/bms-lista",   HTTP_GET,  handleBMSLista);
    server.on("/plano",       HTTP_GET,  handlePlano);
    server.on("/prevstat",    HTTP_GET,  handlePrevStat);
    server.on("/saude",       HTTP_ANY,  handleSaudeBateria);
    server.on("/saude-dados", HTTP_GET,  handleSaudeDados);
    server.on("/iluminacao",  HTTP_GET,  handleIluminacao);
    server.onNotFound(handleNotFound);
    server.begin();
    adicionarLog("Rotas OK v2.0");
}
