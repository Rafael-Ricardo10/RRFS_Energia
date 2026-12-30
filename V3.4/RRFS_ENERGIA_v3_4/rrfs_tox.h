/*
 * rrfs_tox - acesso remoto do RRFS Energia (biblioteca REDUZIDA, nao e o toxcore)
 *
 *   Remoto : relay TCP da rede Tox + segunda camada (compativel com cripto_l2.py)
 *   Local  : TCP direto na porta 33500 + descoberta UDP 33501 (sem internet)
 *
 * PROTOCOLO QUE O CLIENTE PRECISA SEGUIR
 *   ID (204 hex) = endereco(76: chave do relay 64 + 12) + pub_l2(64) + psk(64)
 *   Relay : handshake do TCP relay do Tox -> OOB para a chave do ESP32 com
 *           "RRFS1" + HMAC-SHA512(psk, "knock"|chave_do_cliente)[0..15]
 *           -> routing request para a chave do ESP32
 *   Quadro: [mais(1)][pedaco <= 1200]; mais=1 indica que ha outro pedaco
 *   Local : [tamanho(2, big-endian)][quadro]
 *   Farol : "RRFS1?" nonce(16) HMAC(psk,"farol"|nonce)[0..15]
 *           resposta "RRFS1!" nonce(16) porta(2) HMAC(psk,"farol-r"|nonce|porta)[0..15]
 *   Mensagem: cripto_l2 SEM compressao e com no maximo ~600 bytes (cliente -> ESP32)
 */
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <sodium.h>

#define RT_RELAYS          1      // 1 relay por vez (economiza RAM)
#define RT_SESSOES         2      // clientes conectados ao mesmo tempo
#define RT_MSG_MAX      1800      // maior mensagem ESP32 -> cliente
#define RT_RX_MAX        640      // maior mensagem cliente -> ESP32
#define RT_PEDACO       1200
#define RT_PKT_MAX      1300      // pacote do relay (o cliente manda no maximo RT_RX_MAX)
#define RT_PORTA_LAN   33500
#define RT_PORTA_FAROL 33501

struct RtIdentidade {            // gerada no 1o uso e salva na NVS
    uint8_t relaySk[32];
    uint8_t l2Sk[32];
    uint8_t psk[32];
    uint8_t nospam[4];
};
struct RtRelay { const char* host; uint16_t porta; const char* chaveHex; };

typedef bool (*RtAutorizar)(const uint8_t pubL2[32]);
typedef void (*RtMensagem)(int sessao, const char* json, size_t n);

class RrfsTox {
public:
    static void novaIdentidade(RtIdentidade& id);   // chamar com WiFi/BT ligado
    bool iniciar(const RtIdentidade& id, const RtRelay* lista, int n,
                 RtAutorizar aut, RtMensagem msg);
    void parar();
    void atualizar(uint32_t agoraMs);               // nao bloqueia
    bool enviar(int sessao, const char* json, size_t n);
    void transmitir(const char* json, size_t n);    // para todos os conectados
    void derrubarTodos();
    void fecharRelays();                            // libera os sockets
    void idTexto(char out[205]) const;
    bool usarRelays = true;                         // false sem internet/roteador
    void definirIpLocal(const char* ip);
    int  relaysConectados() const;
    int  clientesConectados() const;

private:
    struct Relay {
        int fd = -1; uint8_t estado = 0; int idx = -1;
        uint8_t tmpSk[32]; uint8_t chave[32]; uint8_t comum[32];
        uint8_t nEnv[24], nRec[24];
        uint8_t rx[RT_PKT_MAX + 2]; size_t nrx = 0;
        uint32_t tInicio = 0, tRx = 0, tPing = 0, tProx = 0;
    };
    struct Sessao {
        bool usada = false, pronta = false;
        int relay = -1;              // -1 = rede local
        uint8_t conn = 0;            // id no relay
        int fd = -1;                 // socket local
        uint8_t par[32];             // chave do par no relay
        uint8_t kEnv[32], kRec[32];
        uint64_t ctrEnv = 0; int64_t maxRec = -1; uint64_t janela = 0;
        uint8_t msg[RT_RX_MAX]; size_t nmsg = 0;
        uint8_t lan[RT_RX_MAX + 3]; size_t nlan = 0;
        uint32_t tRx = 0;
    };
    Relay _r[RT_RELAYS];
    Sessao _s[RT_SESSOES];
    RtIdentidade _id;
    const RtRelay* _lista = nullptr; int _nLista = 0, _prox = 0;
    RtAutorizar _aut = nullptr; RtMensagem _msg = nullptr;
    uint8_t _relayPk[32], _l2Pk[32];
    uint8_t _vistos[16][32]; int _iVisto = 0;
    int _srv = -1, _udp = -1;
    uint32_t _agora = 0;
    char _ip[16] = {0};
    uint8_t _tx[RT_MSG_MAX + 64];
    uint8_t _pkt[RT_PKT_MAX + 2];

    void _abrirRelay(Relay& r);
    void _fecharRelay(int i);
    void _atenderRelay(int i);
    void _pacoteRelay(int i, const uint8_t* p, size_t n);
    bool _mandarRelay(int i, const uint8_t* p, size_t n);
    void _atenderLocal();
    void _farol();
    int  _novaSessao(int relay);
    void _fecharSessao(int i);
    void _fragmento(int s, const uint8_t* p, size_t n);
    void _quadro(int s);
    bool _hs1(int s);
    bool _mandarQuadro(int s, const uint8_t* p, size_t n);
};
