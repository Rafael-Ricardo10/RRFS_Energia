"""Conexao com o RRFS Energia: rede local primeiro, relay Tox quando estiver fora."""
import os, json, time, hmac, queue, struct, socket, select, hashlib, threading
from nacl.bindings import (crypto_box, crypto_box_open, crypto_box_keypair,
                           crypto_box_beforenm, crypto_box_afternm, crypto_box_open_afternm)
import cripto_l2 as L

PORTA_FAROL, PORTA_LAN, PEDACO = 33501, 33500, 1200
MAX_ENVIO = 600                       # o ESP32 aceita mensagens curtas
RELAYS = [                            # a mesma lista do firmware (rrfs_relays.h)
    ("172.105.109.31", 33445, "D46E97CF995DC1820B92B7D899E152A217D36ABE22730FEA4B6BF1BFC06C617C"),
    ("144.217.167.73", 33445, "7E5668E0EE09E19F320AD47902419331FFEE147BB3606769CFBE921A2A2FD34C"),
    ("172.104.215.182", 443, "DA2BD927E01CD05EBCC2574EBE5BEBB10FF59AE0B2105A7D1E2B40E49BB20239"),
    ("188.245.84.166", 443, "96B66D300BA2B59B98FC42DB1325E7092388F0379593E680ABDBEA03B9C9CE03"),
    ("119.59.101.63", 443, "197F746696062FA3BD07BB3BC0656ABD6692B4DAA27DACF0F474754F2B09B060"),
]


class Canal:
    """Socket com quadros [tamanho(2)][dados]."""
    def __init__(self, s):
        self.s, self.buf = s, b""

    def bruto(self, dados):
        self.s.sendall(dados)

    def ler_exato(self, n, prazo=6):
        fim = time.time() + prazo
        while len(self.buf) < n:
            if not select.select([self.s], [], [], max(0, fim - time.time()))[0]:
                raise TimeoutError("sem resposta")
            d = self.s.recv(4096)
            if not d:
                raise ConnectionError("conexao fechada")
            self.buf += d
        r, self.buf = self.buf[:n], self.buf[n:]
        return r

    def pacotes(self, espera):
        """Todos os quadros ja completos."""
        if select.select([self.s], [], [], espera)[0]:
            d = self.s.recv(8192)
            if not d:
                raise ConnectionError("conexao fechada")
            self.buf += d
        r = []
        while len(self.buf) >= 2:
            n = struct.unpack(">H", self.buf[:2])[0]
            if len(self.buf) < n + 2:
                break
            r.append(self.buf[2:n + 2])
            self.buf = self.buf[n + 2:]
        return r


class Local(Canal):
    nome = "Rede local"

    def __init__(self, ip, porta=PORTA_LAN):
        super().__init__(socket.create_connection((ip, porta), 3))
        self.ip = ip

    def enviar(self, frag):
        self.bruto(struct.pack(">H", len(frag)) + frag)

    def fragmentos(self, espera):
        return self.pacotes(espera)


def _inc(n):
    return ((int.from_bytes(n, "big") + 1) % (1 << 192)).to_bytes(24, "big")


class Relay(Canal):
    nome = "Internet (relay Tox)"

    def __init__(self, host, porta, chave_hex, esp_pk, psk):
        super().__init__(socket.create_connection((host, porta), 4))
        rk = bytes.fromhex(chave_hex)
        pk, sk = crypto_box_keypair()
        tpk, tsk = crypto_box_keypair()
        self.ne = os.urandom(24)
        n = os.urandom(24)
        self.bruto(pk + n + crypto_box(tpk + self.ne, n, rk, sk))
        r = self.ler_exato(96)
        c = crypto_box_open(r[24:], r[:24], rk, sk)
        self.k = crypto_box_beforenm(c[:32], tsk)
        self.nr = c[32:]
        marca = hmac.new(psk, b"knock" + pk, hashlib.sha512).digest()[:16]
        self._w(b"\x04" + os.urandom(8))
        self._w(b"\x06" + esp_pk + b"RRFS1" + marca)     # "batida": avisa o ESP32
        self._w(b"\x00" + esp_pk)                        # pede a ligacao
        self.cid, ligado, fim = None, False, time.time() + 5
        while not ligado:
            if time.time() > fim:
                raise TimeoutError("o sistema nao esta neste relay")
            for d in self._r(0.3):
                if d[0] == 1:
                    self.cid = d[1]
                elif d[0] == 2 and d[1] == self.cid:
                    ligado = True

    def _w(self, dados):
        c = crypto_box_afternm(dados, self.ne, self.k)
        self.ne = _inc(self.ne)
        self.bruto(struct.pack(">H", len(c)) + c)

    def _r(self, espera):
        r = []
        for c in self.pacotes(espera):
            d = crypto_box_open_afternm(c, self.nr, self.k)
            self.nr = _inc(self.nr)
            if d[0] == 4:                                # ping do relay
                self._w(b"\x05" + d[1:])
            else:
                r.append(d)
        return r

    def enviar(self, frag):
        self._w(bytes([self.cid]) + frag)

    def fragmentos(self, espera):
        r = []
        for d in self._r(espera):
            if d[0] == 3 and d[1] == self.cid:
                raise ConnectionError("o sistema desconectou")
            if d[0] == self.cid:
                r.append(d[1:])
        return r


class Conexao(threading.Thread):
    """evento(tipo, dado): 'estado' (texto, ligado) | 'status' dict | 'resp' (chave, obj) | 'msg' texto"""

    def __init__(self, pasta, ident, ip_manual, evento):
        super().__init__(daemon=True)
        addr, pub, psk = L.separar_id_rrfs(ident)
        self.esp_pk, self.pub_esp = bytes.fromhex(addr[:64]), bytes.fromhex(pub)
        self.psk, self.ip_manual, self.evento = bytes.fromhex(psk), ip_manual, evento
        self.priv, self.pub = L.gerar_chave_cliente(os.path.join(pasta, "identidade", "cliente.key"))
        self.ip_arq = os.path.join(pasta, "config", "ultimo_ip.txt")
        self.cache_dir = os.path.join(pasta, "cache", pub[:12].lower())   # um por sistema
        os.makedirs(self.cache_dir, exist_ok=True)
        self.fila, self.na_fila = queue.Queue(), set()
        self.parar_ev, self.refazer = threading.Event(), threading.Event()
    # ── cache ────────────────────────────────────────────
    def _arq(self, chave):
        return os.path.join(self.cache_dir, chave + ".json")

    def cache(self, chave):
        try:
            with open(self._arq(chave), encoding="utf-8") as f:
                return json.load(f)
        except (OSError, ValueError):
            return None

    def _gravar(self, chave, obj):
        with open(self._arq(chave) + ".tmp", "w", encoding="utf-8") as f:
            json.dump(obj, f)
        os.replace(self._arq(chave) + ".tmp", self._arq(chave))

    # ── pedidos ──────────────────────────────────────────
    def pedir(self, nome, args=None, acao=False, depois=()):
        chave = nome + ("_" + str(args["i"]) if args and "i" in args else "")
        if not acao:
            if chave in self.na_fila:
                return                                   # ja pedido: nao repete
            self.na_fila.add(chave)
        self.fila.put((nome, dict(args or {}), chave, acao, tuple(depois)))

    def parar(self):
        self.parar_ev.set()

    # ── descoberta ───────────────────────────────────────
    def _ips_salvos(self):
        ips = [self.ip_manual] if self.ip_manual else []
        try:
            with open(self.ip_arq) as f:
                ips.append(f.read().strip())
        except OSError:
            pass
        return [i for i in ips if i]

    def _farol(self, espera=1.2):
        n = os.urandom(16)
        pedido = b"RRFS1?" + n + hmac.new(self.psk, b"farol" + n, hashlib.sha512).digest()[:16]
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as u:
            u.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
            for ip in ["255.255.255.255"] + self._ips_salvos():
                try:
                    u.sendto(pedido, (ip, PORTA_FAROL))
                except OSError:
                    pass
            fim = time.time() + espera
            while select.select([u], [], [], max(0, fim - time.time()))[0]:
                r, de = u.recvfrom(100)
                if len(r) == 40 and r[:6] == b"RRFS1!" and r[6:22] == n and hmac.compare_digest(
                        r[24:], hmac.new(self.psk, b"farol-r" + n + r[22:24], hashlib.sha512).digest()[:16]):
                    return de[0], struct.unpack(">H", r[22:24])[0]
        return None

    def _ligar(self):
        achado = self._farol()
        for ip, porta in ([achado] if achado else []) + [(i, PORTA_LAN) for i in self._ips_salvos()]:
            try:
                return Local(ip, porta)
            except OSError:
                pass
        for host, porta, chave in RELAYS:
            if self.parar_ev.is_set():
                break
            try:
                return Relay(host, porta, chave, self.esp_pk, self.psk)
            except Exception:
                pass
        return None

    # ── ciclo principal ──────────────────────────────────
    def run(self):
        while not self.parar_ev.is_set():
            self.evento("estado", ("Procurando o sistema...", False))
            link = None
            try:
                link = self._ligar()
                if link:
                    self._sessao(link)
            except Exception as e:
                self.evento("estado", (f"Conexao perdida: {e}", False))
            finally:
                if link:
                    link.s.close()
            self.parar_ev.wait(4)

    def _sessao(self, link):
        l2 = L.CamadaL2("cliente", self.priv, self.psk, pub_servidor=self.pub_esp)

        def mandar(q):
            for i in range(0, len(q), PEDACO):
                link.enviar(bytes([i + PEDACO < len(q)]) + q[i:i + PEDACO])

        def selar(obj):                                  # igual ao cripto_l2, sem compressao
            s = l2._sess[0]
            corpo = b"\x00" + json.dumps(obj, separators=(",", ":")).encode()
            if len(corpo) > MAX_ENVIO:
                raise ValueError("comando grande demais")
            ctr, s.ctr_env = s.ctr_env, s.ctr_env + 1
            aad = b"RRFS" + struct.pack(">Q", ctr)
            return b"\x01" + struct.pack(">Q", ctr) + s.env.encrypt(L._nonce(ctr), corpo, aad)

        while not self.fila.empty():                     # nada antigo e executado depois
            self.fila.get_nowait()
        self.na_fila.clear()
        self.evento("estado", (f"{link.nome}: autenticando...", False))
        mandar(l2.iniciar(0))
        ini = rx = ping = time.time()
        buf, partes, atual, seq = b"", [], None, 0
        while not self.parar_ev.is_set():
            for frag in link.fragmentos(0.15):
                buf += frag[1:]
                if frag[0]:
                    continue
                quadro, buf = buf, b""
                m, _ = l2.abrir(0, quadro)
                if not m:
                    continue
                rx = time.time()
                t = m.get("tipo")
                if t == "l2_pronto":
                    self.evento("estado", (f"Conectado - {link.nome}", True))
                    self.pedir("assinar", acao=True)
                elif t == "l2_refazer":
                    return
                elif t == "dica_rede" and m.get("ips"):
                    with open(self.ip_arq, "w") as f:
                        f.write(m["ips"][0])
                elif t == "ev":
                    self.evento("status", m["d"])
                elif t == "resp" and atual and m.get("id") == atual[0]:
                    _, nome, args, chave, acao, depois = atual
                    if m.get("igual"):
                        obj = (self.cache(chave) or {}).get("d")
                    else:
                        partes.append(m["d"])
                        if not m["fim"]:
                            continue
                        try:
                            obj = json.loads("".join(partes))
                        except ValueError:
                            obj = None
                        if obj is not None and not acao:
                            self._gravar(chave, {"h": m.get("h"), "d": obj})
                    self.na_fila.discard(chave)
                    if acao:
                        if nome not in ("assinar", "ping") and obj:
                            self.evento("msg", obj.get("msg", ""))
                        for d in depois:
                            self.pedir(d)
                    elif obj is not None and not m.get("igual"):
                        self.evento("resp", (chave, obj))
                    atual, partes = None, []
            agora = time.time()
            if not l2.pronto(0):
                if agora - ini > 8:
                    self.evento("estado", ("Aguardando aceite no painel do ESP32", False))
                    return
                continue
            if atual and agora - atual_t > 20:
                self.na_fila.discard(atual[3])
                atual, partes = None, []
            if not atual:
                try:
                    nome, args, chave, acao, depois = self.fila.get_nowait()
                except queue.Empty:
                    if agora - ping > 25:
                        ping = agora
                        self.pedir("ping", acao=True)
                else:
                    seq += 1
                    if not acao:
                        c = self.cache(chave)
                        if c and c.get("h"):
                            args["h"] = c["h"]           # so volta se mudou
                    try:
                        mandar(selar({"tipo": "cmd", "id": seq, "nome": nome, "args": args}))
                        atual, atual_t, partes = (seq, nome, args, chave, acao, depois), agora, []
                    except ValueError as e:
                        self.evento("msg", str(e))
            if agora - rx > 60:
                raise TimeoutError("sem resposta do sistema")
            if isinstance(link, Relay) and agora - ini > 60 and not atual:
                ini = agora
                if self._farol(0.4):                     # voltou para casa: usa a rede local
                    return
