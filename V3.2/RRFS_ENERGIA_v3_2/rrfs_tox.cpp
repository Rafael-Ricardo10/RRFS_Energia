#include "rrfs_tox.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#ifdef ARDUINO
#include <lwip/sockets.h>
#include <lwip/netdb.h>
#else
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <netdb.h>
#include <sys/select.h>
#endif
#ifndef MSG_NOSIGNAL
#define MSG_NOSIGNAL 0
#endif

enum { RL_LIVRE = 0, RL_CONECTANDO, RL_HANDSHAKE, RL_OK };

// No ESP32 a libsodium funciona sem sodium_init(), e em algumas versoes do nucleo
// chama-lo nem liga ("undefined reference to ..._aegis..."). Por isso so no PC.
static bool iniciarSodium() {
#ifdef ARDUINO
    return true;
#else
    return sodium_init() >= 0;
#endif
}

// ═══ utilitarios ═══
static void naoBloquear(int fd) { fcntl(fd, F_SETFL, fcntl(fd, F_GETFL, 0) | O_NONBLOCK); }

static bool enviarTudo(int fd, const uint8_t* p, size_t n) {
    int voltas = 0;
    while (n) {
        int w = send(fd, p, n, MSG_NOSIGNAL);
        if (w > 0) { p += w; n -= w; continue; }
        if (w < 0 && errno != EAGAIN && errno != EWOULDBLOCK) return false;
        if (++voltas > 4) return false;
        fd_set f; FD_ZERO(&f); FD_SET(fd, &f);
        timeval tv = {0, 50000};
        select(fd + 1, nullptr, &f, nullptr, &tv);
    }
    return true;
}
static void incNonce(uint8_t n[24]) { for (int i = 23; i >= 0; i--) if (++n[i]) break; }

static void hmac512(const uint8_t* k, size_t nk, const void* a, size_t na,
                    const void* b, size_t nb, uint8_t out[64]) {
    crypto_auth_hmacsha512_state st;
    crypto_auth_hmacsha512_init(&st, k, nk);
    if (na) crypto_auth_hmacsha512_update(&st, (const uint8_t*)a, na);
    if (nb) crypto_auth_hmacsha512_update(&st, (const uint8_t*)b, nb);
    crypto_auth_hmacsha512_final(&st, out);
}
// HKDF-SHA512 igual ao _kdf() do cripto_l2.py  (n = 2 ou 3 chaves de 32 bytes)
static void kdf(const uint8_t ck[32], const uint8_t* m, size_t nm, uint8_t* out, int n) {
    static const uint8_t info[] = "RRFS-L2-v1";
    uint8_t prk[64], t[64], bloco[64 + 11];
    hmac512(ck, 32, m, nm, nullptr, 0, prk);
    size_t feito = 0, total = 32 * n, nt = 0;
    for (uint8_t i = 1; feito < total; i++) {
        memcpy(bloco, t, nt); memcpy(bloco + nt, info, 10); bloco[nt + 10] = i;
        hmac512(prk, 64, bloco, nt + 11, nullptr, 0, t);
        nt = 64;
        size_t c = total - feito < 64 ? total - feito : 64;
        memcpy(out + feito, t, c); feito += c;
    }
    sodium_memzero(prk, sizeof(prk)); sodium_memzero(t, sizeof(t));
}
static void nonceCtr(uint64_t c, uint8_t n[12]) {
    memset(n, 0, 12);
    for (int i = 0; i < 8; i++) n[11 - i] = (uint8_t)(c >> (8 * i));
}
static bool abrirAead(uint8_t* out, const uint8_t* c, size_t nc, const uint8_t* aad,
                      size_t naad, uint64_t ctr, const uint8_t k[32]) {
    uint8_t n[12]; nonceCtr(ctr, n);
    unsigned long long l;
    return crypto_aead_chacha20poly1305_ietf_decrypt(out, &l, nullptr, c, nc, aad, naad, n, k) == 0;
}
static size_t selarAead(uint8_t* out, const uint8_t* m, size_t nm, const uint8_t* aad,
                        size_t naad, uint64_t ctr, const uint8_t k[32]) {
    uint8_t n[12]; nonceCtr(ctr, n);
    unsigned long long l;
    crypto_aead_chacha20poly1305_ietf_encrypt(out, &l, m, nm, aad, naad, nullptr, n, k);
    return (size_t)l;
}
static bool campoHex(const char* json, const char* chave, uint8_t* out, size_t n) {
    char alvo[8]; snprintf(alvo, sizeof(alvo), "\"%s\"", chave);
    const char* p = strstr(json, alvo);
    if (!p) return false;
    p += strlen(alvo);
    while (*p == ' ' || *p == ':') p++;
    if (*p++ != '"') return false;
    const char* f = strchr(p, '"');
    if (!f || (size_t)(f - p) != n * 2) return false;
    size_t l;
    return sodium_hex2bin(out, n, p, n * 2, nullptr, &l, nullptr) == 0 && l == n;
}

// ═══ API ═══
void RrfsTox::novaIdentidade(RtIdentidade& id) {
    if (!iniciarSodium()) return;
    randombytes_buf(&id, sizeof(id));
}

bool RrfsTox::iniciar(const RtIdentidade& id, const RtRelay* lista, int n,
                      RtAutorizar aut, RtMensagem msg) {
    if (!iniciarSodium() || n < 1) return false;
    _id = id; _lista = lista; _nLista = n; _aut = aut; _msg = msg;
    crypto_scalarmult_base(_relayPk, _id.relaySk);
    crypto_scalarmult_base(_l2Pk, _id.l2Sk);
    memset(_vistos, 0, sizeof(_vistos));
    _prox = randombytes_uniform(n);

    sockaddr_in a; memset(&a, 0, sizeof(a));
    a.sin_family = AF_INET; a.sin_addr.s_addr = htonl(INADDR_ANY);
    int um = 1;
    _srv = socket(AF_INET, SOCK_STREAM, 0);
    if (_srv >= 0) {
        setsockopt(_srv, SOL_SOCKET, SO_REUSEADDR, &um, sizeof(um));
        a.sin_port = htons(RT_PORTA_LAN);
        if (bind(_srv, (sockaddr*)&a, sizeof(a)) || listen(_srv, 2)) { close(_srv); _srv = -1; }
        else naoBloquear(_srv);
    }
    _udp = socket(AF_INET, SOCK_DGRAM, 0);
    if (_udp >= 0) {
        setsockopt(_udp, SOL_SOCKET, SO_REUSEADDR, &um, sizeof(um));
        a.sin_port = htons(RT_PORTA_FAROL);
        if (bind(_udp, (sockaddr*)&a, sizeof(a))) { close(_udp); _udp = -1; }
        else naoBloquear(_udp);
    }
    return true;
}

void RrfsTox::parar() {
    for (int i = 0; i < RT_RELAYS; i++) if (_r[i].estado != RL_LIVRE) _fecharRelay(i);
    derrubarTodos();
    if (_srv >= 0) close(_srv);
    if (_udp >= 0) close(_udp);
    _srv = _udp = -1; _lista = nullptr;
}

void RrfsTox::fecharRelays() { for (int i = 0; i < RT_RELAYS; i++) if (_r[i].estado != RL_LIVRE) _fecharRelay(i); }

void RrfsTox::derrubarTodos() { for (int i = 0; i < RT_SESSOES; i++) _fecharSessao(i); }

void RrfsTox::idTexto(char out[205]) const {
    uint8_t a[38];
    memcpy(a, _relayPk, 32); memcpy(a + 32, _id.nospam, 4);
    a[36] = a[37] = 0;
    for (int i = 0; i < 36; i++) a[36 + (i % 2)] ^= a[i];
    sodium_bin2hex(out, 77, a, 38);
    sodium_bin2hex(out + 76, 65, _l2Pk, 32);
    sodium_bin2hex(out + 140, 65, _id.psk, 32);
    for (char* p = out; *p; p++) if (*p >= 'a') *p -= 32;
}

void RrfsTox::definirIpLocal(const char* ip) { snprintf(_ip, sizeof(_ip), "%s", ip ? ip : ""); }
int RrfsTox::relaysConectados() const { int c = 0; for (auto& r : _r) c += r.estado == RL_OK; return c; }
int RrfsTox::clientesConectados() const { int c = 0; for (auto& s : _s) c += s.usada && s.pronta; return c; }

void RrfsTox::atualizar(uint32_t agoraMs) {
    if (!_lista) return;
    _agora = agoraMs;
    for (int i = 0; i < RT_RELAYS; i++) {
        Relay& r = _r[i];
        if (r.estado == RL_LIVRE) {
            if (usarRelays && (int32_t)(_agora - r.tProx) >= 0) { _abrirRelay(r); break; }  // 1 por volta
        } else _atenderRelay(i);
    }
    _atenderLocal();
    _farol();
    for (int i = 0; i < RT_SESSOES; i++) {
        Sessao& s = _s[i];
        if (s.usada && _agora - s.tRx > (s.pronta ? 120000UL : 20000UL)) _fecharSessao(i);
    }
}

// ═══ relay ═══
void RrfsTox::_abrirRelay(Relay& r) {
    int idx = -1;
    for (int t = 0; t < _nLista && idx < 0; t++) {
        int c = _prox++ % _nLista;
        bool emUso = false;
        for (auto& o : _r) if (o.estado != RL_LIVRE && o.idx == c) emUso = true;
        if (!emUso) idx = c;
    }
    r.tProx = _agora + 5000;
    if (idx < 0) return;
    const RtRelay& d = _lista[idx];
    size_t l;
    if (sodium_hex2bin(r.chave, 32, d.chaveHex, 64, nullptr, &l, nullptr) || l != 32) return;
    char porta[8]; snprintf(porta, sizeof(porta), "%u", d.porta);
    addrinfo h; memset(&h, 0, sizeof(h));
    h.ai_family = AF_INET; h.ai_socktype = SOCK_STREAM;
    addrinfo* res = nullptr;
    if (getaddrinfo(d.host, porta, &h, &res) || !res) return;
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd >= 0) {
        naoBloquear(fd);
        if (connect(fd, res->ai_addr, res->ai_addrlen) && errno != EINPROGRESS) { close(fd); fd = -1; }
    }
    freeaddrinfo(res);
    if (fd < 0) return;
    r.fd = fd; r.idx = idx; r.estado = RL_CONECTANDO; r.nrx = 0; r.tInicio = _agora;
}

void RrfsTox::_fecharRelay(int i) {
    Relay& r = _r[i];
    for (int s = 0; s < RT_SESSOES; s++)
        if (_s[s].usada && _s[s].relay == i) { _s[s].relay = -2; _fecharSessao(s); }
    if (r.fd >= 0) close(r.fd);
    r.fd = -1; r.estado = RL_LIVRE; r.tProx = _agora + 5000;
}

bool RrfsTox::_mandarRelay(int i, const uint8_t* p, size_t n) {
    Relay& r = _r[i];
    if (r.estado != RL_OK || n + 16 > RT_PKT_MAX) return false;
    _pkt[0] = (uint8_t)((n + 16) >> 8); _pkt[1] = (uint8_t)(n + 16);
    crypto_box_easy_afternm(_pkt + 2, p, n, r.nEnv, r.comum);
    incNonce(r.nEnv);
    if (enviarTudo(r.fd, _pkt, n + 18)) return true;
    _fecharRelay(i);
    return false;
}

void RrfsTox::_atenderRelay(int i) {
    Relay& r = _r[i];
    if (r.estado == RL_CONECTANDO) {
        fd_set f; FD_ZERO(&f); FD_SET(r.fd, &f);
        timeval tv = {0, 0};
        if (select(r.fd + 1, nullptr, &f, nullptr, &tv) > 0) {
            int e = 0; socklen_t le = sizeof(e);
            getsockopt(r.fd, SOL_SOCKET, SO_ERROR, &e, &le);
            if (e) { _fecharRelay(i); return; }
            uint8_t claro[56], out[128];                 // handshake do cliente
            uint8_t tmpPk[32];
            crypto_box_keypair(tmpPk, r.tmpSk);
            randombytes_buf(r.nEnv, 24);
            memcpy(claro, tmpPk, 32); memcpy(claro + 32, r.nEnv, 24);
            memcpy(out, _relayPk, 32); randombytes_buf(out + 32, 24);
            if (crypto_box_easy(out + 56, claro, 56, out + 32, r.chave, _id.relaySk) ||
                !enviarTudo(r.fd, out, 128)) { _fecharRelay(i); return; }
            r.estado = RL_HANDSHAKE;
        } else if (_agora - r.tInicio > 8000) _fecharRelay(i);
        return;
    }
    for (int voltas = 0; voltas < 4 && r.estado != RL_LIVRE; voltas++) {
        int g = recv(r.fd, r.rx + r.nrx, sizeof(r.rx) - r.nrx, 0);
        if (g == 0 || (g < 0 && errno != EAGAIN && errno != EWOULDBLOCK)) { _fecharRelay(i); return; }
        if (g < 0) break;
        r.nrx += g;
        if (r.estado == RL_HANDSHAKE) {
            if (r.nrx < 96) continue;
            uint8_t claro[56];
            if (crypto_box_open_easy(claro, r.rx + 24, 72, r.rx, r.chave, _id.relaySk) ||
                crypto_box_beforenm(r.comum, claro, r.tmpSk)) { _fecharRelay(i); return; }
            memcpy(r.nRec, claro + 32, 24);
            memmove(r.rx, r.rx + 96, r.nrx -= 96);
            r.estado = RL_OK; r.tRx = _agora; r.tPing = _agora;
            uint8_t ping[9] = {4, 1, 0, 0, 0, 0, 0, 0, 0};    // confirma a conexao
            if (!_mandarRelay(i, ping, 9)) return;
        }
        while (r.estado == RL_OK && r.nrx >= 2) {
            size_t n = ((size_t)r.rx[0] << 8) | r.rx[1];
            if (n < 17 || n > RT_PKT_MAX) { _fecharRelay(i); return; }
            if (r.nrx < n + 2) break;
            if (crypto_box_open_easy_afternm(r.rx + 2, r.rx + 2, n, r.nRec, r.comum)) { _fecharRelay(i); return; }
            incNonce(r.nRec);
            r.tRx = _agora;
            _pacoteRelay(i, r.rx + 2, n - 16);
            if (r.estado != RL_OK) return;
            memmove(r.rx, r.rx + n + 2, r.nrx -= n + 2);
        }
    }
    if (r.estado == RL_HANDSHAKE && _agora - r.tInicio > 10000) _fecharRelay(i);
    else if (r.estado == RL_OK) {
        if (_agora - r.tRx > 90000UL) _fecharRelay(i);
        else if (_agora - r.tPing > 30000UL) {
            r.tPing = _agora;
            uint8_t ping[9] = {4, 1, 0, 0, 0, 0, 0, 0, 0};
            _mandarRelay(i, ping, 9);
        }
    }
}

void RrfsTox::_pacoteRelay(int i, const uint8_t* p, size_t n) {
    if (!n) return;
    auto achar = [&](uint8_t conn) {
        for (int s = 0; s < RT_SESSOES; s++)
            if (_s[s].usada && _s[s].relay == i && _s[s].conn == conn) return s;
        return -1;
    };
    if (p[0] >= 16) { int s = achar(p[0]); if (s >= 0) _fragmento(s, p + 1, n - 1); return; }
    switch (p[0]) {
        case 1: {                                   // resposta de rota
            if (n < 34 || p[1] < 16) return;
            for (int s = 0; s < RT_SESSOES; s++)
                if (_s[s].usada && _s[s].relay == i && !memcmp(_s[s].par, p + 2, 32)) _s[s].conn = p[1];
            break;
        }
        case 3: {                                   // par desconectou
            if (n < 2) return;
            int s = achar(p[1]);
            if (s >= 0) _fecharSessao(s);
            break;
        }
        case 4: {                                   // ping
            if (n != 9) return;
            uint8_t pong[9]; memcpy(pong, p, 9); pong[0] = 5;
            _mandarRelay(i, pong, 9);
            break;
        }
        case 7: {                                   // "batida" (OOB) de um cliente
            if (n != 1 + 32 + 21 || memcmp(p + 33, "RRFS1", 5)) return;
            uint8_t par[32]; memcpy(par, p + 1, 32);
            uint8_t h[64];
            hmac512(_id.psk, 32, "knock", 5, par, 32, h);
            if (sodium_memcmp(h, p + 38, 16)) return;       // nao tem o ID: ignora
            for (int s = 0; s < RT_SESSOES; s++)
                if (_s[s].usada && !memcmp(_s[s].par, par, 32)) _fecharSessao(s);
            int s = _novaSessao(i);
            if (s < 0) return;
            memcpy(_s[s].par, par, 32);
            uint8_t req[33]; req[0] = 0; memcpy(req + 1, par, 32);
            _mandarRelay(i, req, 33);
            break;
        }
    }
}

// ═══ rede local ═══
void RrfsTox::_atenderLocal() {
    if (_srv < 0) return;
    int fd = accept(_srv, nullptr, nullptr);
    if (fd >= 0) {
        int s = _novaSessao(-1);
        if (s < 0) close(fd);
        else { naoBloquear(fd); _s[s].fd = fd; }
    }
    for (int i = 0; i < RT_SESSOES; i++) {
        Sessao& s = _s[i];
        if (!s.usada || s.relay != -1) continue;
        for (int voltas = 0; voltas < 4; voltas++) {
            int g = recv(s.fd, s.lan + s.nlan, sizeof(s.lan) - s.nlan, 0);
            if (g == 0 || (g < 0 && errno != EAGAIN && errno != EWOULDBLOCK)) { _fecharSessao(i); break; }
            if (g < 0) break;
            s.nlan += g;
            while (s.usada && s.nlan >= 2) {
                size_t n = ((size_t)s.lan[0] << 8) | s.lan[1];
                if (n < 1 || n > RT_RX_MAX) { _fecharSessao(i); break; }
                if (s.nlan < n + 2) break;
                _fragmento(i, s.lan + 2, n);
                if (!s.usada) break;
                memmove(s.lan, s.lan + n + 2, s.nlan -= n + 2);
            }
            if (!s.usada) break;
        }
    }
}

void RrfsTox::_farol() {
    if (_udp < 0) return;
    uint8_t b[64]; sockaddr_in de; socklen_t l = sizeof(de);
    int g = recvfrom(_udp, b, sizeof(b), 0, (sockaddr*)&de, &l);
    if (g != 38 || memcmp(b, "RRFS1?", 6)) return;
    uint8_t h[64];
    hmac512(_id.psk, 32, "farol", 5, b + 6, 16, h);
    if (sodium_memcmp(h, b + 22, 16)) return;
    uint8_t r[40], m[18];
    memcpy(r, "RRFS1!", 6); memcpy(r + 6, b + 6, 16);
    r[22] = RT_PORTA_LAN >> 8; r[23] = RT_PORTA_LAN & 0xff;
    memcpy(m, b + 6, 16); m[16] = r[22]; m[17] = r[23];
    hmac512(_id.psk, 32, "farol-r", 7, m, 18, h);
    memcpy(r + 24, h, 16);
    sendto(_udp, r, sizeof(r), 0, (sockaddr*)&de, l);
}

// ═══ sessoes e segunda camada ═══
int RrfsTox::_novaSessao(int relay) {
    for (int i = 0; i < RT_SESSOES; i++) {
        Sessao& s = _s[i];
        if (s.usada) continue;
        s.usada = true; s.pronta = false; s.relay = relay; s.conn = 0; s.fd = -1;
        s.nmsg = s.nlan = 0; s.ctrEnv = 0; s.maxRec = -1; s.janela = 0; s.tRx = _agora;
        memset(s.par, 0, 32);
        return i;
    }
    return -1;
}

void RrfsTox::_fecharSessao(int i) {
    Sessao& s = _s[i];
    if (!s.usada) return;
    s.usada = s.pronta = false;
    if (s.fd >= 0) { close(s.fd); s.fd = -1; }
    if (s.relay >= 0 && s.conn) { uint8_t d[2] = {3, s.conn}; _mandarRelay(s.relay, d, 2); }
    sodium_memzero(s.kEnv, 32); sodium_memzero(s.kRec, 32);
}

void RrfsTox::_fragmento(int i, const uint8_t* p, size_t n) {
    Sessao& s = _s[i];
    if (n < 1 || s.nmsg + n - 1 >= RT_RX_MAX) { _fecharSessao(i); return; }
    memcpy(s.msg + s.nmsg, p + 1, n - 1);
    s.nmsg += n - 1;
    if (p[0]) return;
    _quadro(i);
    s.nmsg = 0;
}

bool RrfsTox::_mandarQuadro(int i, const uint8_t* p, size_t n) {
    Sessao& s = _s[i];
    uint8_t f[RT_PEDACO + 4];
    size_t pos = 0;
    do {
        size_t c = n - pos > RT_PEDACO ? RT_PEDACO : n - pos;
        uint8_t mais = pos + c < n;
        if (s.relay < 0) {
            f[0] = (uint8_t)((c + 1) >> 8); f[1] = (uint8_t)(c + 1); f[2] = mais;
            memcpy(f + 3, p + pos, c);
            if (!enviarTudo(s.fd, f, c + 3)) { _fecharSessao(i); return false; }
        } else {
            f[0] = s.conn; f[1] = mais;
            memcpy(f + 2, p + pos, c);
            if (!s.conn || !_mandarRelay(s.relay, f, c + 2)) return false;
        }
        pos += c;
    } while (pos < n);
    return true;
}

void RrfsTox::_quadro(int i) {
    Sessao& s = _s[i];
    if (!s.nmsg) return;
    if (s.msg[0] == 0) {                                  // handshake (em claro)
        s.msg[s.nmsg] = 0;
        if (strstr((char*)s.msg + 1, "\"hs1\"")) _hs1(i);
        return;
    }
    if (s.msg[0] != 1 || s.nmsg < 26 || !s.pronta) return;
    uint64_t ctr = 0;
    for (int k = 1; k <= 8; k++) ctr = (ctr << 8) | s.msg[k];
    if (ctr >= ((uint64_t)1 << 48)) return;
    int64_t d = s.maxRec - (int64_t)ctr;
    if (d >= 64 || (d >= 0 && ((s.janela >> d) & 1))) return;    // repetido/antigo
    uint8_t aad[12] = {'R', 'R', 'F', 'S'};
    memcpy(aad + 4, s.msg + 1, 8);
    uint8_t* c = s.msg + 9;
    size_t nc = s.nmsg - 9;
    if (!abrirAead(c, c, nc, aad, 12, ctr, s.kRec)) return;
    if (d < 0) { s.janela = (-d >= 64) ? 1 : ((s.janela << -d) | 1); s.maxRec = ctr; }
    else s.janela |= (uint64_t)1 << d;
    s.tRx = _agora;
    size_t np = nc - 16;
    if (np < 1 || c[0] != 0) return;                      // comprimido: nao aceito
    c[np] = 0;
    if (_msg) _msg(i, (const char*)c + 1, np - 1);
}

bool RrfsTox::_hs1(int i) {
    Sessao& s = _s[i];
    const char* j = (const char*)s.msg + 1;
    uint8_t ec[32], es[48], er[32];
    if (!campoHex(j, "e", ec, 32) || !campoHex(j, "s", es, 48) || !campoHex(j, "r", er, 32)) return false;
    for (auto& v : _vistos) if (!memcmp(v, ec, 32)) return false;

    static const uint8_t rotulo[] = "RRFS-L2-v1";
    uint8_t h[64], m[64], k[96], ck[32], sc[32], tmp[32], aad[80];
    crypto_hash_sha512(h, rotulo, 10);                    // CK0
    if (crypto_scalarmult(m, _id.l2Sk, ec)) return false;
    memcpy(m + 32, _id.psk, 32);
    kdf(h, m, 64, k, 2); memcpy(ck, k, 32);
    if (!abrirAead(sc, es, 48, ec, 32, 0, k + 32)) return false;
    if (crypto_scalarmult(m, _id.l2Sk, sc)) return false;
    kdf(ck, m, 32, k, 2); memcpy(ck, k, 32);
    memcpy(aad, ec, 32); memcpy(aad + 32, es, 48);
    if (!abrirAead(tmp, er, 32, aad, 80, 0, k + 32)) return false;
    if (!_aut || !_aut(sc)) return false;                 // so cliente aprovado
    memcpy(_vistos[_iVisto++ % 16], ec, 32);

    uint8_t sk[32], pk[32], ok[18];
    randombytes_buf(sk, 32);
    crypto_scalarmult_base(pk, sk);
    if (crypto_scalarmult(m, sk, ec) || crypto_scalarmult(m + 32, sk, sc)) return false;
    kdf(ck, m, 64, k, 2); memcpy(ck, k, 32);
    selarAead(ok, (const uint8_t*)"ok", 2, pk, 32, 0, k + 32);
    kdf(ck, nullptr, 0, k, 3);
    memcpy(s.kRec, k + 32, 32);                           // k_c2s
    memcpy(s.kEnv, k + 64, 32);                           // k_s2c
    sodium_memzero(sk, 32); sodium_memzero(k, sizeof(k)); sodium_memzero(m, sizeof(m));
    s.pronta = true; s.ctrEnv = 0; s.maxRec = -1; s.janela = 0; s.tRx = _agora;

    char hPk[65], hOk[37];
    sodium_bin2hex(hPk, sizeof(hPk), pk, 32);
    sodium_bin2hex(hOk, sizeof(hOk), ok, 18);
    _tx[0] = 0;
    int n = snprintf((char*)_tx + 1, sizeof(_tx) - 1,
                     "{\"tipo\":\"hs2\",\"e\":\"%s\",\"r\":\"%s\"}", hPk, hOk);
    if (!_mandarQuadro(i, _tx, n + 1)) return false;
    if (_ip[0]) {                                         // IP local para conexao direta
        char d[80];
        int nd = snprintf(d, sizeof(d), "{\"tipo\":\"dica_rede\",\"ips\":[\"%s\"],\"porta\":%d}",
                          _ip, RT_PORTA_LAN);
        enviar(i, d, nd);
    }
    return true;
}

bool RrfsTox::enviar(int i, const char* json, size_t n) {
    if (i < 0 || i >= RT_SESSOES || !_s[i].usada || !_s[i].pronta || n > RT_MSG_MAX) return false;
    Sessao& s = _s[i];
    uint64_t ctr = s.ctrEnv++;
    _tx[0] = 1;
    for (int k = 0; k < 8; k++) _tx[1 + k] = (uint8_t)(ctr >> (8 * (7 - k)));
    uint8_t aad[12] = {'R', 'R', 'F', 'S'};
    memcpy(aad + 4, _tx + 1, 8);
    _tx[9] = 0;                                           // flag: sem compressao
    memcpy(_tx + 10, json, n);
    size_t c = selarAead(_tx + 9, _tx + 9, n + 1, aad, 12, ctr, s.kEnv);
    return _mandarQuadro(i, _tx, 9 + c);
}

void RrfsTox::transmitir(const char* json, size_t n) {
    for (int i = 0; i < RT_SESSOES; i++) enviar(i, json, n);
}
