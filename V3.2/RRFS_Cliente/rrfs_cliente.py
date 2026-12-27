#!/usr/bin/env python3
"""RRFS Energia - cliente de mesa (PyQt6, X11 e Wayland)."""
import os, re, sys, io, json, time, shutil, zipfile, tempfile, threading, urllib.request, urllib.parse
from PyQt6.QtCore import Qt, QTimer, QObject, pyqtSignal, QRectF, QPointF
from PyQt6.QtGui import (QIcon, QPixmap, QPainter, QColor, QLinearGradient, QPolygonF, QPen, QAction)
from PyQt6.QtWidgets import *
from PyQt6.QtNetwork import QLocalServer, QLocalSocket
import cripto_l2 as L
from rede import Conexao

RAIZ = os.path.dirname(os.path.abspath(__file__))
DADOS = os.path.join(RAIZ, "dados")
for sub in ("identidade", "config", "cache", "logs", "backup", "icones"):
    os.makedirs(os.path.join(DADOS, sub), exist_ok=True)
os.chmod(os.path.join(DADOS, "identidade"), 0o700)
ARQ_CFG = os.path.join(DADOS, "config", "cliente.json")
ARQ_ID = os.path.join(DADOS, "identidade", "sistema.id")
VERSAO = open(os.path.join(RAIZ, "versao.txt")).read().strip()
REPO = "Rafael-Ricardo10/RRFS_Energia"
LINK = "https://github.com/" + REPO
PASTA_FW = "Update_Copilado"
NOME_FW = re.compile(r"^RRFS_Energia_V(\d+(?:\.\d+)+)\.bin$", re.I)


def numero(v):
    return tuple(int(x) for x in re.findall(r"\d+", str(v)))


def notas(caminho):
    """Descrição do último commit do caminho: é o 'o que há de novo'."""
    try:
        u = f"https://api.github.com/repos/{REPO}/commits?per_page=1&path={urllib.parse.quote(caminho)}"
        return json.loads(baixar(u))[0]["commit"]["message"][:1500]
    except Exception:
        return "(descrição indisponível; veja " + LINK + ")"


def porcentagens(painel, casa, bat):
    """+ fornece/carrega, - consome/descarrega. Base: toda a energia disponível."""
    total = max(painel + max(-bat, 0), casa + max(bat, 0))
    if total <= 0.15:
        return 0, 0, 0
    return 100 * painel / total, -100 * casa / total, 100 * bat / total


class Fluxo(QWidget):
    """Setas mostram para onde a energia vai. Bateria: corrente positiva = carregando."""
    a = (0.0, 0.0, 0.0)

    def __init__(self):
        super().__init__()
        self.setMinimumHeight(190)
        self.fase = 0.0
        self.relogio = QTimer(self)
        self.relogio.timeout.connect(self.andar)
        self.relogio.start(40)

    def andar(self):
        if self.isVisible():
            self.fase = (self.fase + 0.02) % 1
            self.update()

    def mostrar(self, painel, casa, bat):
        self.a = (painel, casa, bat)
        self.update()

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        w, h = self.width(), self.height()
        meio = QPointF(w / 2, 45)
        painel, casa, bat = self.a
        nos = (("☀️ Painel", painel, QPointF(70, 45), painel > 0.15, "#ffc83d"),
               ("🏠 Casa", casa, QPointF(w - 70, 45), casa > 0.15, "#4fc3f7"),
               ("🔋 Bateria", bat, QPointF(w / 2, h - 25), abs(bat) > 0.15, "#59d98c"))
        for i, (nome, amp, pos, ativo, cor) in enumerate(nos):
            de, para = (pos, meio) if i == 0 or (i == 2 and amp < 0) else (meio, pos)
            p.setPen(QPen(QColor(cor if ativo else "#555555"), 3))
            p.drawLine(de, para)
            if ativo:
                d = para - de
                u = d / max((d.x() ** 2 + d.y() ** 2) ** 0.5, 1)
                lado = QPointF(-u.y(), u.x()) * 7
                for k in range(3):                       # setas em movimento
                    ponta = de + d * ((self.fase + k / 3) % 1)
                    p.drawLine(ponta, ponta - u * 10 + lado)
                    p.drawLine(ponta, ponta - u * 10 - lado)
            r = QRectF(pos.x() - 65, pos.y() - 22, 130, 44)
            pct = porcentagens(painel, casa, bat)[i]
            p.setBrush(QColor("#1b1f27"))
            p.drawRoundedRect(r, 8, 8)
            p.setPen(QColor("white"))
            p.drawText(r, Qt.AlignmentFlag.AlignCenter, f"{nome}\n{abs(amp):.1f} A  {pct:+.0f}%" if round(pct) else f"{nome}\n{abs(amp):.1f} A  0%")


def baixar(url):
    return urllib.request.urlopen(urllib.request.Request(url, headers={"User-Agent": "rrfs"}), timeout=60).read()


def ler(arq, padrao=""):
    try:
        with open(arq, encoding="utf-8") as f:
            return f.read()
    except OSError:
        return padrao


def gravar(arq, texto, modo=0o600):
    fd = os.open(arq, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, modo)
    with os.fdopen(fd, "w", encoding="utf-8") as f:
        f.write(texto)


def logo(n=256):
    """Sol sobre painel solar com raio."""
    pm = QPixmap(n, n)
    pm.fill(Qt.GlobalColor.transparent)
    p = QPainter(pm)
    p.setRenderHint(QPainter.RenderHint.Antialiasing)
    p.scale(n / 256, n / 256)
    p.setPen(Qt.PenStyle.NoPen)
    g = QLinearGradient(0, 0, 256, 256)
    g.setColorAt(0, QColor("#14385c")); g.setColorAt(1, QColor("#07111f"))
    p.setBrush(g); p.drawRoundedRect(QRectF(4, 4, 248, 248), 58, 58)
    p.setPen(QPen(QColor("#ffc83d"), 12, cap=Qt.PenCapStyle.RoundCap))
    for a, b, c, d in ((128, 22, 128, 40), (66, 46, 79, 60), (190, 46, 177, 60), (40, 102, 58, 102), (198, 102, 216, 102)):
        p.drawLine(a, b, c, d)
    p.setPen(Qt.PenStyle.NoPen)
    s = QLinearGradient(0, 58, 0, 150)
    s.setColorAt(0, QColor("#ffe066")); s.setColorAt(1, QColor("#ff9f1c"))
    p.setBrush(s); p.drawEllipse(QPointF(128, 106), 50, 50)
    pt = lambda *v: QPolygonF([QPointF(v[i], v[i + 1]) for i in range(0, len(v), 2)])
    p.setBrush(QColor("#2bb3ff")); p.drawPolygon(pt(56, 146, 200, 146, 228, 222, 28, 222))
    p.setPen(QPen(QColor("#07111f"), 5))
    p.drawLine(44, 184, 212, 184); p.drawLine(104, 146, 90, 222); p.drawLine(152, 146, 166, 222)
    p.setPen(QPen(QColor("#07111f"), 7)); p.setBrush(QColor("#ffffff"))
    p.drawPolygon(pt(146, 70, 92, 160, 124, 160, 108, 226, 172, 130, 138, 130, 164, 70))
    p.end()
    return pm


ESTILO = """
QWidget { background:#0f141b; color:#dbe4ee; font-size:13px; }
QListWidget { background:#0a0e13; border:0; padding:6px; min-width:170px; max-width:170px; }
QListWidget::item { padding:10px; border-radius:8px; }
QListWidget::item:selected { background:#1d4e7a; color:white; }
QFrame#card, QGroupBox { background:#171e28; border:1px solid #263242; border-radius:12px; }
QLabel { background:transparent; }
QGroupBox { margin-top:16px; padding:12px; }
QGroupBox::title { subcontrol-origin:margin; left:12px; color:#7cc4ff; }
QPushButton { background:#1f6fb2; border:0; border-radius:7px; padding:7px 14px; color:white; }
QPushButton:hover { background:#2985d0; }
QLineEdit, QComboBox, QSpinBox, QPlainTextEdit, QTableWidget { background:#0b1017; border:1px solid #2b394b; border-radius:6px; padding:4px; }
QHeaderView::section { background:#1b2532; border:0; padding:6px; }
QProgressBar { border:0; border-radius:7px; background:#0b1017; text-align:center; height:18px; }
QProgressBar::chunk { background:#2e9e5b; border-radius:7px; }
"""


class Ponte(QObject):
    sinal = pyqtSignal(str, object)


class Grafico(QWidget):
    """Barras simples: [(rotulo, valor)]."""
    def __init__(self, cor="#ffc83d"):
        super().__init__()
        self.itens, self.cor = [], cor
        self.setMinimumHeight(150)

    def definir(self, itens):
        self.itens = itens
        self.update()

    def paintEvent(self, _):
        if not self.itens:
            return
        p = QPainter(self)
        w = self.width() / len(self.itens)
        topo = max(v for _, v in self.itens) or 1
        alt = self.height() - 34
        for i, (r, v) in enumerate(self.itens):
            h = alt * v / topo
            p.fillRect(QRectF(i * w + 3, 16 + alt - h, max(1, w - 6), h), QColor(self.cor))
            if w > 28:
                p.setPen(QColor("#dbe4ee"))
                p.drawText(QRectF(i * w, 0, w, 16), Qt.AlignmentFlag.AlignCenter, f"{v:.0f}")
                p.drawText(QRectF(i * w, self.height() - 16, w, 16), Qt.AlignmentFlag.AlignCenter, r)


def tabela(colunas):
    t = QTableWidget(0, len(colunas))
    t.setHorizontalHeaderLabels(colunas)
    t.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
    t.verticalHeader().hide()
    t.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
    t.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
    t.setMinimumHeight(170)
    return t


def encher(t, linhas):
    t.setRowCount(len(linhas))
    for i, l in enumerate(linhas):
        for j, v in enumerate(l):
            item = QTableWidgetItem(str(v))
            item.setTextAlignment(Qt.AlignmentFlag.AlignCenter)      # embaixo do titulo
            t.setItem(i, j, item)


class Janela(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("RRFS Energia")
        self.resize(1000, 700)
        self.cfg = json.loads(ler(ARQ_CFG, "{}") or "{}")
        self.st, self.con, self.sair_de_verdade, self.ligado = {}, None, False, False
        self.campos, self.cards, self.resp, self.topicos = {}, {}, {}, []
        self.ponte = Ponte()
        self.ponte.sinal.connect(self.evento)

        self.menu = QListWidget()
        self.pilha = QStackedWidget()
        meio = QWidget(); h = QHBoxLayout(meio); h.setContentsMargins(0, 0, 0, 0)
        h.addWidget(self.menu); h.addWidget(self.pilha, 1)
        self.setCentralWidget(meio)
        for nome, fn, tops in (
                ("📊 Painel", self.pg_painel, ["plano", "previsao_ler"]),
                ("🔋 Bateria e BMS", self.pg_bateria, ["config_ler"]),
                ("💡 Controle", self.pg_controle, ["config_ler", "iluminacao"]),
                ("🔍 Sensores", self.pg_sensores, ["config_ler", "calib_ler"]),
                ("☀️ Previsão", self.pg_previsao, ["config_ler", "previsao_ler", "prevstat"]),
                ("📈 Histórico", self.pg_historico, ["historico"]),
                ("🧩 Padrões", self.pg_padroes, ["padroes"]),
                ("🩺 Saúde", self.pg_saude, ["saude_ler", "saude_hist"]),
                ("📋 Logs", self.pg_logs, ["logs"]),
                ("⚙️ Sistema", self.pg_sistema, ["config_ler"]),
                ("🔗 Conexão e versão", self.pg_conexao, [])):
            corpo = QWidget()
            v = QVBoxLayout(corpo); v.setAlignment(Qt.AlignmentFlag.AlignTop)
            fn(v)
            rol = QScrollArea(); rol.setWidgetResizable(True); rol.setFrameShape(QFrame.Shape.NoFrame)
            rol.setWidget(corpo)
            self.pilha.addWidget(rol); self.menu.addItem(nome); self.topicos.append(tops)
        self.menu.currentRowChanged.connect(self.abrir_pagina)
        self.menu.setCurrentRow(0)
        self.estado = QLabel("Sem ID configurado")
        self.statusBar().addPermanentWidget(self.estado)
        self.relogio = QTimer(self, timeout=self.atualizar_pagina)
        self.relogio.start(30000)                 # pedido com hash: sem mudanca, quase nada trafega
        self.iniciar_conexao()

    # ── montagem ─────────────────────────────────────────
    def grupo(self, v, titulo):
        g = QGroupBox(titulo); f = QFormLayout(g); v.addWidget(g)
        f.setLabelAlignment(Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter)
        f.setFormAlignment(Qt.AlignmentFlag.AlignTop)
        return f

    def botao(self, texto, fn, confirmar=None):
        b = QPushButton(texto)
        def clicar():
            if confirmar and QMessageBox.question(self, "Confirmar", confirmar) != QMessageBox.StandardButton.Yes:
                return
            fn()
        b.clicked.connect(clicar)
        return b

    def acao(self, texto, nome, args=None, depois=("config_ler",), confirmar=None):
        return self.botao(texto, lambda: self.enviar(nome, args() if callable(args) else args, depois), confirmar)

    def campo(self, f, chave, rotulo, tipo=None):
        if isinstance(tipo, list):
            w = QComboBox()
            for t, v in tipo:
                w.addItem(t, v)
        else:
            w = QLineEdit()
            if tipo == "senha":
                w.setEchoMode(QLineEdit.EchoMode.Password)
        self.campos[chave] = w
        f.addRow(rotulo, w)
        return w

    def val(self, c):
        w = self.campos[c]
        return str(w.currentData()) if isinstance(w, QComboBox) else w.text().strip()

    def por(self, c, v):
        w = self.campos[c]
        if w.hasFocus():
            return
        if isinstance(w, QComboBox):
            w.setCurrentIndex(max(0, w.findData(str(v))))
        else:
            w.setText(str(v))

    def card(self, g, i, chave, titulo, cor):
        fr = QFrame(); fr.setObjectName("card")
        v = QVBoxLayout(fr)
        t = QLabel(titulo); t.setStyleSheet("color:#8fa3b8")
        n = QLabel("--"); n.setStyleSheet(f"font-size:24px;font-weight:bold;color:{cor}")
        s = QLabel(""); s.setWordWrap(True); s.setStyleSheet("color:#8fa3b8;font-size:11px")
        for w in (t, n, s):
            w.setAlignment(Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter)
            v.addWidget(w)
        g.addWidget(fr, i // 3, i % 3)
        self.cards[chave] = (n, s)

    def texto(self, v):
        l = QLabel("--"); l.setWordWrap(True); l.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        v.addWidget(l)
        return l

    def pg_painel(self, v):
        g = QGridLayout(); v.addLayout(g)
        for i, (k, t, c) in enumerate((("painel", "☀️ Painel", "#ffc83d"), ("casa", "🏠 Casa", "#4fc3f7"),
                                       ("bat", "🔋 Bateria", "#59d98c"), ("banco", "⚡ Banco", "#c792ea"),
                                       ("tempo", "⏱️ Autonomia", "#ff9f6e"), ("inv", "🔌 Inversor", "#ffd866"),
                                       ("cargas", "💡 Cargas externas", "#f7e26b"), ("bms", "📶 BMS", "#7cc4ff"),
                                       ("prev", "🌤️ Previsão", "#ffb454"))):
            self.card(g, i, k, t, c)
        self.fluxo = Fluxo(); v.addWidget(self.fluxo)
        self.soc = QProgressBar(); v.addWidget(self.soc)
        self.l_plano = self.texto(v)
        self.l_prev = self.texto(v)
        self.l_sis = self.texto(v)

    def pg_bateria(self, v):
        f = self.grupo(v, "Banco de baterias")
        self.campo(f, "modo", "Ligação", [("Uma bateria", "1"), ("Paralelo", "2"), ("Série", "3"), ("Série e paralelo", "4")])
        self.campo(f, "nS", "Em série"); self.campo(f, "nP", "Em paralelo")
        f.addRow(self.acao("Salvar banco", "bateria", lambda: {"acao": "config_banco", "modo": self.val("modo"),
                 "nS_serie": self.val("nS"), "nP_paralelo": self.val("nP"), "nS_completo": self.val("nS"),
                 "nP_completo": self.val("nP")}))
        f = self.grupo(v, "Proteção")
        self.campo(f, "reserva", "Reserva mínima (%)")
        f.addRow(self.acao("Salvar reserva", "bateria", lambda: {"acao": "protecao", "reserva": self.val("reserva")}))
        f = self.grupo(v, "BMS Bluetooth")
        self.l_bms = QLabel("--"); self.l_bms.setStyleSheet("font-size:15px;font-weight:bold"); self.l_bms.setWordWrap(True)
        f.addRow(self.l_bms)
        self.campo(f, "mac", "Endereço MAC")
        f.addRow(self.acao("Salvar MAC", "bms", lambda: {"acao": "salvar_mac", "mac": self.val("mac")}))
        h = QHBoxLayout()
        for t, a in (("Reconectar", "reconectar"), ("Desconectar", "desconectar"), ("Remover", "limpar")):
            h.addWidget(self.acao(t, "bms", {"acao": a}, confirmar="Remover o BMS?" if a == "limpar" else None))
        h.addWidget(self.botao("Procurar BMS", self.procurar_bms))
        f.addRow(h)
        self.t_bms = tabela(["MAC (duplo clique usa)", "Nome", "Sinal (dBm)"])
        self.t_bms.cellDoubleClicked.connect(lambda l, _: self.campos["mac"].setText(self.t_bms.item(l, 0).text()))
        f.addRow(self.t_bms)

    def procurar_bms(self):
        self.enviar("bms_scan", None, ())
        QTimer.singleShot(8000, lambda: self.con and self.con.pedir("bms_lista"))

    def pg_controle(self, v):
        f = self.grupo(v, "Iluminação e fonte")
        self.l_ilum = []
        for i, (n, a) in enumerate((("Claridade", "c"), ("Jardim", "j"), ("Fonte", "f"))):
            l = QLabel("--"); self.l_ilum.append(l)
            h = QHBoxLayout(); h.addWidget(l, 1)
            h.addWidget(self.acao("Ativar / desativar", "controle", {"acao": "ilum_toggle_" + a}, ("config_ler", "iluminacao")))
            f.addRow(n, h)
        self.campo(f, "hc", "Claridade desliga (HH:MM)")
        f.addRow(self.acao("Salvar horário", "controle", lambda: {"acao": "ilum_hc", "hc": self.val("hc")}))
        self.campo(f, "jh", "Jardim desliga (hora)")
        f.addRow(self.acao("Salvar hora", "controle", lambda: {"acao": "ilum_jh", "jh": self.val("jh")}))
        f.addRow(self.acao("Medir consumo agora", "controle", {"acao": "ilum_cal"}, ("iluminacao",)))
        self.campo(f, "lim_lamp", "SOC mínimo da claridade (%)")
        f.addRow(self.acao("Salvar SOC", "controle", lambda: {"acao": "lim_lamp", "lim_lamp": self.val("lim_lamp")}))
        f = self.grupo(v, "Relés")
        nomes = (("inv_inva", "Inversor"), ("inv_lamp", "Claridade"), ("inv_jard", "Jardim"), ("inv_fonte", "Fonte"))
        for k, (c, n) in enumerate(nomes):
            h = QHBoxLayout(); w = QComboBox(); w.addItem("Normal", "0"); w.addItem("Invertido", "1")
            self.campos[c] = w; h.addWidget(w, 1)
            h.addWidget(self.acao("Testar 7 s", "rele_teste", {"k": str(k)}, (), f"Ligar o relé {n} por 7 s?"))
            f.addRow(n, h)
        f.addRow(self.acao("Salvar inversão", "controle",
                 lambda: {"acao": "reles", **{c: self.val(c) for c, _ in nomes}}, confirmar="Aplicar a inversão dos relés?"))
        f = self.grupo(v, "Modo teste (60 s)")
        h = QHBoxLayout()
        h.addWidget(self.acao("Entrar", "controle", {"acao": "entrar_teste"}, confirmar="O monitor automático fica suspenso. Continuar?"))
        h.addWidget(self.acao("Sair", "controle", {"acao": "sair_teste"}))
        f.addRow(h)
        for k, (_, n) in enumerate(nomes):
            h = QHBoxLayout()
            h.addWidget(self.acao("Ligar", "controle", {"acao": "teste_rele", "k": str(k), "on": "1"}, ()))
            h.addWidget(self.acao("Desligar", "controle", {"acao": "teste_rele", "k": str(k), "on": "0"}, ()))
            f.addRow(n, h)

    def pg_sensores(self, v):
        f = self.grupo(v, "Sinal AC do inversor")
        self.campo(f, "lim_ac", "Limiar (50 a 2000 mV)")
        f.addRow(self.acao("Salvar limiar", "controle", lambda: {"acao": "lim_ac", "lim_ac": self.val("lim_ac")}))
        f = self.grupo(v, "Calibração automática do sensor do painel")
        self.l_cal = QLabel("--"); self.l_cal.setWordWrap(True); f.addRow(self.l_cal)
        h = QHBoxLayout()
        h.addWidget(self.acao("Iniciar", "calib", {"acao": "iniciar"}, ("calib_ler",), "O inversor será desligado. Iniciar?"))
        h.addWidget(self.acao("Cancelar", "calib", {"acao": "cancelar"}, ("calib_ler",)))
        f.addRow(h)
        self.t_cal = QTimer(self, timeout=lambda: self.con and self.pilha.currentIndex() == 3 and self.isVisible()
                            and self.resp.get("calib_ler", {}).get("fase", 0) and self.con.pedir("calib_ler"))
        self.t_cal.start(3000)

    def pg_previsao(self, v):
        f = self.grupo(v, "Configuração")
        self.campo(f, "lat", "Latitude"); self.campo(f, "lon", "Longitude")
        self.campo(f, "kw", "Painéis (kW)"); self.campo(f, "ctrl_a", "Controlador (A, 0 = sem limite)")
        self.campo(f, "ativa", "Ativa", [("Sim", "1"), ("Não", "0")])
        f.addRow(self.acao("Salvar", "previsao", lambda: {"acao": "config_prev", "lat": self.val("lat"), "lon": self.val("lon"),
                 "painel_kw": self.val("kw"), "ctrl_a": self.val("ctrl_a"), "ativa": self.val("ativa")}, ("config_ler",)))
        h = QHBoxLayout()
        h.addWidget(self.acao("Buscar agora", "previsao", {"acao": "buscar_agora"}, ("previsao_ler", "prevstat")))
        h.addWidget(self.acao("Zerar calibração", "previsao", {"acao": "reset_calib_prev"}, ("prevstat",), "Zerar a calibração?"))
        f.addRow(h)
        v.addWidget(QLabel("Próximos 7 dias (Ah)"))
        self.g_prev = Grafico(); v.addWidget(self.g_prev)
        self.l_stat = self.texto(v)

    def pg_historico(self, v):
        self.l_tot = self.texto(v)
        v.addWidget(QLabel("Geração do painel por dia (Ah)"))
        self.g_hist = Grafico(); v.addWidget(self.g_hist)
        self.t_dias = tabela(["Dia", "Painel (Ah)", "Casa (Ah)", "Carregou (Ah)", "Cedeu (Ah)"])
        self.t_dias.cellClicked.connect(self.ver_dia); v.addWidget(self.t_dias)
        v.addWidget(QLabel("Hora a hora do dia escolhido (Ah)"))
        self.t_horas = tabela(["Hora", "Painel (Ah)", "Casa (Ah)", "Carga (Ah)", "Descarga (Ah)", "Base (A)"]); v.addWidget(self.t_horas)
        v.addWidget(QLabel("Eventos de consumo forte"))
        self.t_ev = tabela(["Início", "Duração (s)", "Corrente (A)", "Pico (A)", "Solar %"]); v.addWidget(self.t_ev)
        v.addWidget(self.acao("Apagar histórico e padrões", "config", {"acao": "reset_historico", "confirmar": "SIM"},
                              ("historico",), "Apagar TODO o histórico? Não há como desfazer."))
        self.dia_i = None

    def ver_dia(self, linha, _=0):
        d = self.resp.get("historico", {}).get("dias", [])
        if linha < len(d) and self.con:
            self.dia_i = d[linha]["i"]
            chave = f"dia_{self.dia_i}"
            c = self.con.cache(chave)
            if c:
                self.mostrar(chave, c["d"])
            self.con.pedir("dia", {"i": str(self.dia_i)})

    def pg_padroes(self, v):
        self.l_pad = self.texto(v)
        self.t_pad = tabela(["Consumo (A)", "Pico (A)", "Por vez (Ah)", "Vezes/dia", "Hoje (vezes)", "Duração", "Horários (h)", "Próximas (h)"])
        v.addWidget(self.t_pad)

    def pg_saude(self, v):
        self.l_saude = self.texto(v)
        v.addWidget(QLabel("Resistência interna por dia (mΩ)"))
        self.g_ri = Grafico("#4db6ac"); v.addWidget(self.g_ri)
        self.t_cap = tabela(["Dia", "Janela %", "Capacidade (Ah)", "SOH %"]); v.addWidget(self.t_cap)
        f = self.grupo(v, "Ajustes")
        self.campo(f, "nom", "Capacidade nominal (Ah, 0 = BMS)")
        f.addRow(self.acao("Salvar", "saude", lambda: {"acao": "nominal", "nom": self.val("nom")}, ("config_ler", "saude_ler")))
        f.addRow(self.acao("Nova referência de resistência", "saude", {"acao": "reset_ri"}, ("saude_ler",), "Medir nova referência?"))
        f.addRow(self.acao("Apagar medidas", "saude", {"acao": "reset_saude"}, ("saude_ler", "saude_hist"), "Apagar as medidas?"))

    def pg_logs(self, v):
        self.p_logs = QPlainTextEdit(); self.p_logs.setReadOnly(True); self.p_logs.setMinimumHeight(520)
        v.addWidget(self.p_logs)

    def pg_sistema(self, v):
        f = self.grupo(v, "Relógio")
        self.campo(f, "fuso_h", "Fuso (horas)"); self.campo(f, "fuso_m", "Fuso (minutos)")
        f.addRow(self.acao("Salvar fuso", "config", lambda: {"acao": "fuso", "fuso_h": self.val("fuso_h"), "fuso_m": self.val("fuso_m")}))
        f.addRow(self.acao("Usar a hora deste computador", "config",
                 lambda: {"acao": "hora_manual", "dh": time.strftime("%Y-%m-%dT%H:%M")}, ()))
        f.addRow(self.acao("Sincronizar pela internet", "config", {"acao": "ntp_agora"}, ()))
        f = self.grupo(v, "Senha do painel do ESP32")
        for c, t in (("pass_atual", "Atual"), ("pass_nova", "Nova"), ("pass_conf", "Repita")):
            self.campo(f, c, t, "senha")
        f.addRow(self.acao("Trocar senha", "config",
                 lambda: {"acao": "senha", **{c: self.val(c) for c in ("pass_atual", "pass_nova", "pass_conf")}}, ()))
        v.addWidget(self.acao("Reiniciar o ESP32", "reiniciar", None, (), "Reiniciar o sistema de energia?"))

    def pg_conexao(self, v):
        f = self.grupo(v, "Sistema")
        self.campo(f, "id", "ID do painel do ESP32", "senha")
        self.campo(f, "ip", "IP fixo (opcional)")
        self.campos["ip"].setText(self.cfg.get("ip", ""))
        self.campos["id"].setText(ler(ARQ_ID))
        f.addRow(self.botao("Salvar e conectar", self.salvar_conexao))
        _, pub = L.gerar_chave_cliente(os.path.join(DADOS, "identidade", "cliente.key"))
        k = QLabel(pub[:8].hex()); k.setStyleSheet("font-family:monospace;font-size:16px;color:#ffc83d")
        f.addRow("Meu código (aceite no painel)", k)
        f = self.grupo(v, "Atualização — repositório GitHub")
        link = QLabel(f'<a style="color:#7cc4ff" href="{LINK}">{LINK}</a>'); link.setOpenExternalLinks(True)
        f.addRow(link)
        self.l_fw = QLabel("Versão do sistema: ainda não lida"); self.l_fw.setWordWrap(True); f.addRow(self.l_fw)
        h = QHBoxLayout()
        h.addWidget(self.botao("Verificar agora", lambda: self.verificar_firmware(True)))
        h.addWidget(self.botao("Atualizar o sistema", self.atualizar_esp))
        f.addRow(h)
        f.addRow(self.botao(f"Atualizar o cliente (versão {VERSAO})", self.verificar_versao))
        self.fw_nova, self.fw_url = None, None
        self.t_fw = QTimer(self, timeout=lambda: self.verificar_firmware(False))
        self.t_fw.start(3600000)                       # olha a cada hora, consulta 1x por dia
        QTimer.singleShot(8000, lambda: self.verificar_firmware(False))

    # ── conexao ──────────────────────────────────────────
    def salvar_cfg(self):
        self.cfg.update(ip=self.val("ip"))
        gravar(ARQ_CFG, json.dumps(self.cfg, indent=2))

    def salvar_conexao(self):
        if not L.separar_id_rrfs(self.val("id")):
            QMessageBox.warning(self, "ID", "ID inválido: copie os 204 caracteres do painel.")
            return
        gravar(ARQ_ID, self.val("id"))
        self.salvar_cfg()
        self.iniciar_conexao()

    def iniciar_conexao(self):
        ident = ler(ARQ_ID)
        if self.con:
            self.con.parar()
            self.con = None
        if not L.separar_id_rrfs(ident):
            return
        self.st, self.resp = {}, {}
        ponte = self.ponte
        def emitir(t, d):
            if atual[0] is self.con:           # ignora a conexao antiga
                ponte.sinal.emit(t, d)
        self.con = Conexao(DADOS, ident, self.cfg.get("ip", ""), emitir)
        atual = [self.con]
        ultimo = self.con.cache("status")      # mostra o ultimo estado conhecido
        if ultimo:
            self.st = ultimo
            self.mostrar_status()
        self.con.start()

    def enviar(self, nome, args, depois):
        if not (self.con and self.ligado):
            self.statusBar().showMessage("Sem conexão com o sistema: nada foi enviado", 5000)
            return
        self.con.pedir(nome, args, acao=True, depois=depois)

    def abrir_pagina(self, i):
        self.pilha.setCurrentIndex(i)
        if self.con:
            for t in self.topicos[i]:
                c = self.con.cache(t)
                if c:
                    self.mostrar(t, c["d"])
        self.atualizar_pagina()

    def atualizar_pagina(self):
        if self.con and self.ligado and self.isVisible():
            for t in self.topicos[self.pilha.currentIndex()]:
                self.con.pedir(t)

    def evento(self, tipo, d):
        if tipo == "estado":
            texto, novo = d
            mudou, self.ligado = novo != self.ligado, novo
            self.estado.setText(("🟢 " if novo else "🟠 ") + texto)
            if self.tray:
                self.tray.setToolTip("RRFS Energia - " + texto)
            if mudou and novo:
                for t in ("config_ler", "previsao_ler"):
                    c = self.con.cache(t)
                    if c:
                        self.mostrar(t, c["d"])
                self.con.pedir("config_ler")
                self.con.pedir("previsao_ler")
                self.atualizar_pagina()
        elif tipo == "status":
            self.st.update(d)
            self.con._gravar("status", self.st)
            self.mostrar_status()
        elif tipo == "resp":
            self.mostrar(*d)
        elif tipo == "msg":
            self.statusBar().showMessage(d, 7000)
        elif tipo == "versao":
            self.tratar_versao(*d)

    # ── exibicao ─────────────────────────────────────────
    def mostrar_status(self):
        s = self.st
        g = lambda k, p=0: s.get(k, p)
        def c(k, n, sub=""):
            self.cards[k][0].setText(n); self.cards[k][1].setText(sub)
        c("painel", f"{g('ip'):.1f} A", f"{g('wp'):.0f} W")
        c("casa", f"{g('ic'):.1f} A", f"{g('wc'):.0f} W")
        c("bat", f"{g('ib'):.1f} A", f"{g('wb'):.0f} W | restam {g('cap_banco') * g('soc') / 100:.0f} de {g('cap_banco'):.0f} Ah")
        self.fluxo.mostrar(g("ip"), g("ic"), g("ib"))
        c("banco", f"{g('v_banco'):.2f} V", f"{g('nS')}S {g('nP')}P, {g('cap_banco'):.0f} Ah, {g('ciclos')} ciclos")
        c("tempo", f"{g('tempo_h')}h {g('tempo_m'):02d}min" if g("tempo_val") else "--",
          ("para carregar" if g("tempo_carg") else "até a reserva") + (" | PROTEÇÃO ATIVA" if g("prot") else ""))
        c("inv", "LIGADO" if g("inva") else "desligado", f"{g('nome_baixa', '')} | AC {'ok' if g('ac_baixa_ok') else 'ausente'} "
          f"({g('ac_baixa_mv'):.0f} mV) | falhas {g('fal_baixa')}")
        ativos = [n for n, k in (("Claridade", "le"), ("Jardim", "lj"), ("Fonte", "fo")) if g(k)]
        c("cargas", str(len(ativos)), ", ".join(ativos) or "todas desligadas")
        c("bms", "OK" if g("bms_valido") else "sem dados", f"{g('ble_str', '')} {g('bms_tensao'):.2f} V {g('bms_corr'):.1f} A")
        self.soc.setValue(int(g("soc"))); self.soc.setFormat(f"Carga da bateria: {g('soc'):.0f}%")
        ligado = bool(g("bms_valido"))
        self.l_bms.setText((f"🟢 Conectado: {g('bms_mac', '')}\n{g('bms_tensao'):.2f} V | {g('bms_corr'):.1f} A | {g('bms_soc')} % | "
                            f"{g('bms_cap')} Ah | {g('bms_ciclos')} ciclos") if ligado else f"🟠 {g('ble_str', 'sem dados')} {g('bms_mac', '')}")
        self.mostrar_previsao()
        self.l_sis.setText(f"Data no sistema: {g('data_hora', '--')} | RAM livre: {g('ram'):.0f} KB"
                           + (" | MODO TESTE" if g("modo_teste") else ""))

    def mostrar_previsao(self):
        d = self.resp.get("previsao_ler")
        if not d or not d.get("valido"):
            self.cards["prev"][0].setText("--"); self.cards["prev"][1].setText("sem previsão ainda")
            self.l_prev.setText("Previsão: sem dados")
            return
        prox, hora, hoje, dias = d.get("prox", []), d.get("hora", -1), d.get("hoje", 0), d["dias"]
        amanha = dias[hoje + 1] if hoje + 1 < len(dias) else 0
        volta = next((i for i, a in enumerate(prox) if a >= 0.05), None)
        noite = hora >= 0 and (not prox or prox[0] < 0.05) and (hora >= 17 or hora < 8)
        if noite:
            self.cards["prev"][0].setText("🌙 Noite")
            self.cards["prev"][1].setText(f"sem geração | {'amanhã' if hora >= 17 else 'hoje'} "
                                          f"{amanha if hora >= 17 else dias[hoje]:.1f} Ah")
        else:
            resto = self.st.get("ah_prev_r", 0)
            self.cards["prev"][0].setText(f"{resto:.1f} Ah")
            self.cards["prev"][1].setText(f"resto de hoje | esta hora {self.st.get('ah_prev_h', 0):.1f} Ah | amanhã {amanha:.1f} Ah")
        horas = [f"{(hora + i) % 24:02d}h: {a:.1f} Ah" for i, a in enumerate(prox) if a >= 0.05][:6]
        quando = "" if volta is None or volta == 0 else f"geração volta às {(hora + volta) % 24:02d}h | "
        self.l_prev.setText(f"Previsão usada no plano: {quando}amanhã {amanha:.1f} Ah\nPróximas horas com sol: "
                            + ("  ·  ".join(horas) if horas else "nenhuma nas próximas 24 h"))

    def mostrar(self, k, d):
        if not isinstance(d, dict):
            return
        self.resp[k] = d
        if k == "config_ler":
            if self.fw_nova or d.get("ota"):
                self.tratar_versao(self.fw_nova, self.fw_url, False)
            b, il, pv = d["banco"], d["ilum"], d["prev"]
            for c, val in (("modo", b["modo"]), ("nS", b["nS"]), ("nP", b["nP"]), ("reserva", d["reserva"]),
                           ("mac", d["bms_mac"]), ("hc", il["hc"]), ("jh", il["jh"]), ("lim_lamp", d["lim_lamp"]),
                           ("lim_ac", d["lim_ac"]), ("lat", pv["lat"]), ("lon", pv["lon"]), ("kw", pv["kw"]),
                           ("ctrl_a", pv["ctrl_a"]), ("ativa", int(pv["ativa"])), ("nom", d["nom"]),
                           ("fuso_h", d["fuso_h"]), ("fuso_m", d["fuso_m"])):
                self.por(c, val)
            for c, val in d["reles"].items():
                self.por(c, val)
        elif k == "plano":
            self.l_plano.setText(f"Planejador: menor nível previsto {d['s_min']:.0f}% | margem {d['margem']:.1f} Ah | "
                                 f"redução {d['red_a']:.1f} A | consumo base {d['cons_a']:.1f} A"
                                 + (" | sobra solar" if d["sobra"] else ""))
        elif k == "iluminacao":
            for i, l in enumerate(self.l_ilum):
                est = "desativada" if not d["on"][i] else ("LIGADA" if d["rele"][i] else f"desligada ({d['mot'][i]})")
                l.setText(f"{est} | {d['a'][i]:.2f} A | média {d['ah_dia'][i]:.1f} Ah/dia")
        elif k == "calib_ler":
            self.l_cal.setText(f"Fase {d['fase']}: {d['msg']} | painel {d['ip']:.2f} A, bateria {d['ib']:.2f} A | resta {d['rest']} s")
        elif k == "bms_lista":
            encher(self.t_bms, [(i["mac"], i["nome"], i["rssi"]) for i in d["itens"]])
        elif k == "previsao_ler":
            nomes = [time.strftime("%d/%m", time.localtime(time.time() + 86400 * i)) for i in range(len(d["dias"]))]
            self.g_prev.definir(list(zip(nomes, d["dias"][d.get("hoje", 0):])) if d["valido"] else [])
            self.mostrar_previsao()
        elif k == "prevstat":
            self.l_stat.setText(f"Acerto diário: {d['acc']:.0f}% ({d['n']} dias) | por hora: {d['hacc']:.0f}% | fator {d['fator']:.3f}"
                                if d["acc"] >= 0 else "Acerto: ainda coletando dados")
        elif k == "historico":
            t = d["total"]
            self.l_tot.setText(f"Totais: painel {t['painel']:.0f} Ah | casa {t['casa']:.0f} Ah | "
                               f"carregou {t['carga']:.0f} Ah | cedeu {t['desc']:.0f} Ah")
            encher(self.t_dias, [(x["d"], x["painel"], x["casa"], x["carga"], x["desc"]) for x in d["dias"]])
            self.g_hist.definir([(x["d"][8:], x["painel"]) for x in reversed(d["dias"])])
        elif k == f"dia_{self.dia_i}" and "horas" in d:
            encher(self.t_horas, [(f"{h:02d}h", *l[:4], "--" if l[4] < 0 else l[4]) for h, l in enumerate(d["horas"]) if any(l[:4])])
            encher(self.t_ev, [(f"{e[0] // 60:02d}:{e[0] % 60:02d}", *e[1:]) for e in d["eventos"]])
        elif k == "padroes":
            est = ("sem dados do BMS/relógio", "pausado: sobra solar", "aguardando carga estabilizar", "monitorando",
                   "confirmando um consumo", "consumo conhecido ligado", "consumo novo ligado")
            x = d.get("desc", [0, 0, 0, 0])
            self.l_pad.setText(f"Aprendido com {d['dias']} dia(s) e {d['horas']} h monitoradas\n"
                               f"Detector agora: {est[d['ps']] if 0 <= d['ps'] < 7 else '?'} | eventos hoje: {d.get('hoje', 0)}\n"
                               f"Descartados desde o boot: sem AC/inversor {x[0]}, sobra solar {x[1]}, troca de carga {x[2]}, "
                               f"curto ou fraco {x[3]}\nVezes/dia 0.1 = aconteceu cerca de 1 vez em 10 dias.")
            encher(self.t_pad, [(p["a"], p["pico"], p["ah"], p["por_dia"], p["feitos"], p["dur"], p["horarios"], p["proximas"])
                                for p in d["lista"]])
        elif k == "saude_ler":
            self.l_saude.setText(f"Estado geral: {d['g_txt']}\nResistência: {d['r_txt']} ({d['ri']:.1f} mΩ, referência {d['ri_base']:.1f})\n"
                                 f"Capacidade: {d['c_txt']} ({d['soh']:.0f}%, {d['cap_med']:.0f} de {d['cap_nom']:.0f} Ah)")
        elif k == "saude_hist":
            self.g_ri.definir([(f"{a:02d}/{b:02d}", c) for a, b, c in d["ri"]])
            encher(self.t_cap, [(f"{a:02d}/{b:02d}", j, ah, round(100 * ah / n) if n > 1 else "--") for a, b, j, ah, n in d["cap"]])
        elif k == "logs":
            self.p_logs.setPlainText(d["texto"])
            self.p_logs.verticalScrollBar().setValue(self.p_logs.verticalScrollBar().maximum())
            gravar(os.path.join(DADOS, "logs", "esp32.log"), d["texto"])

    # ── atualizacao do ESP32 ─────────────────────────────
    def versao_instalada(self):
        return self.resp.get("config_ler", {}).get("fw")

    def verificar_firmware(self, manual):
        agora = time.time()
        if not manual and agora - self.cfg.get("fw_consulta", 0) < 86400 and self.cfg.get("fw_url"):
            self.ponte.sinal.emit("versao", (self.cfg.get("fw_nova"), self.cfg.get("fw_url"), False))
            return
        if not manual and agora - self.cfg.get("fw_consulta", 0) < 86400:
            return
        repo = REPO

        def consultar():
            try:
                lista = json.loads(baixar(f"https://api.github.com/repos/{repo}/contents/{PASTA_FW}"))
                achados = [(NOME_FW.match(i["name"]).group(1), i["download_url"]) for i in lista if NOME_FW.match(i["name"])]
                v, url = max(achados, key=lambda a: numero(a[0])) if achados else (None, None)
                self.ponte.sinal.emit("versao", (v, url, manual))
            except Exception as e:
                if manual:
                    self.ponte.sinal.emit("msg", f"Não consegui consultar o GitHub: {e}")
        threading.Thread(target=consultar, daemon=True).start()

    def tratar_versao(self, v, url, manual):
        if manual or url != self.cfg.get("fw_url") or time.time() - self.cfg.get("fw_consulta", 0) >= 86400:
            self.cfg.update(fw_consulta=time.time(), fw_nova=v, fw_url=url)
            gravar(ARQ_CFG, json.dumps(self.cfg, indent=2))
        self.fw_nova, self.fw_url = v, url
        atual = self.versao_instalada()
        nova = bool(v and atual and numero(v) > numero(atual))
        ultima = self.resp.get("config_ler", {}).get("ota", "")
        self.l_fw.setText(f"Instalada: {atual or '?'} | publicada: {v or 'nenhuma'}" + (" | ⬆️ há atualização" if nova else "")
                          + (f"\nÚltima tentativa: {ultima}" if ultima else "")
                          + (f"\nBaixe o código em {LINK}" if "pinos" in ultima else ""))
        if nova and self.tray and self.avisado != v:
            self.avisado = v
            self.tray.showMessage("RRFS Energia", f"Nova versão {v} do sistema. Abra 'Conexão e versão' para atualizar.")
        elif manual and not nova:
            self.statusBar().showMessage("Nenhuma versão mais nova" if atual else "Conecte ao sistema para comparar", 6000)

    def atualizar_esp(self):
        atual = self.versao_instalada()
        if not (self.con and self.ligado):
            aviso = "Conecte ao sistema primeiro."
        elif not atual:
            aviso = "Aguarde: o sistema ainda não informou a versão instalada."
        elif not (self.fw_url and self.fw_nova):
            aviso = "Ainda não há versão consultada no GitHub. Use o botão de verificar."
        elif numero(self.fw_nova) <= numero(atual):
            aviso = f"O sistema (ESP32) já está atualizado: versão {atual}."
        else:
            aviso = None
        if aviso:
            QMessageBox.information(self, "Atualização", aviso)
            return
        if QMessageBox.question(self, "Atualizar o ESP32", f"Instalar a versão {self.fw_nova} no ESP32?\n"
                                "Ele baixa do GitHub e reinicia (1 a 3 min). Não desligue o sistema.\n\nO que há de novo:\n"
                                + notas(f"{PASTA_FW}/RRFS_Energia_V{self.fw_nova}.bin")) != QMessageBox.StandardButton.Yes:
            return
        self.enviar("atualizar_esp", None, ())

    # ── atualizacao do cliente ───────────────────────────
    def verificar_versao(self):
        self.salvar_cfg()
        repo = REPO
        try:
            def baixar(u):
                return urllib.request.urlopen(urllib.request.Request(u, headers={"User-Agent": "rrfs"}), timeout=15).read()
            arvore = json.loads(baixar(f"https://api.github.com/repos/{repo}/git/trees/main?recursive=1"))["tree"]
            achados = [(numero(m[1]), m[1], m[0][:-len("rrfs_cliente.py")]) for x in arvore
                       if (m := re.match(r"^V(\d+(?:\.\d+)+)/(?:.*/)?rrfs_cliente\.py$", x["path"]))]
            if not achados:
                raise RuntimeError("nenhuma pasta Vx.y com o cliente no repositório")
            _, nova, base = max(achados)
            if numero(nova) <= numero(VERSAO):
                QMessageBox.information(self, "Atualização", f"Você já tem a versão mais nova ({VERSAO}).")
                return
            if QMessageBox.question(self, "Atualização", f"Instalar a versão {nova} de {repo}?\n\n"
                                    f"O que há de novo:\n{notas(base + 'rrfs_cliente.py')}") != QMessageBox.StandardButton.Yes:
                return
            raw = f"https://raw.githubusercontent.com/{repo}/main/{urllib.parse.quote(base)}"
            novos = {f: baixar(raw + f) for f in ("rrfs_cliente.py", "rede.py", "cripto_l2.py", "versao.txt")}
            for f, conteudo in novos.items():
                if f.endswith(".py"):
                    compile(conteudo, f, "exec")        # nao instala arquivo quebrado
            bk = os.path.join(DADOS, "backup", VERSAO)
            os.makedirs(bk, exist_ok=True)
            for f, conteudo in novos.items():
                shutil.copy2(os.path.join(RAIZ, f), bk)
                with open(os.path.join(RAIZ, f), "wb") as s:
                    s.write(conteudo)
            QMessageBox.information(self, "Atualização", "Atualizado. Feche pelo menu do ícone e abra de novo.")
        except Exception as e:
            QMessageBox.warning(self, "Atualização", f"Não foi possível atualizar: {e}")

    # ── janela e bandeja ─────────────────────────────────
    tray = None
    avisado = None

    def mostrar_janela(self):
        self.showNormal(); self.raise_(); self.activateWindow()
        self.atualizar_pagina()

    def closeEvent(self, e):
        if self.tray and not self.sair_de_verdade:
            e.ignore(); self.hide()
        else:
            e.accept(); QApplication.quit()


def main():
    app = QApplication(sys.argv)
    app.setApplicationName("RRFS Energia")
    app.setDesktopFileName("rrfs-energia")          # icone na barra de tarefas no Wayland
    nome = f"rrfs-energia-{os.getuid()}"
    s = QLocalSocket(); s.connectToServer(nome)
    if s.waitForConnected(300):
        return 0                                    # ja esta aberto: a outra janela aparece
    QLocalServer.removeServer(nome)
    srv = QLocalServer(); srv.listen(nome)
    pm = logo()
    pm.save(os.path.join(DADOS, "icones", "rrfs.png"))
    if "--gerar-icone" in sys.argv:
        return 0
    icone = QIcon(pm)
    app.setWindowIcon(icone)
    app.setStyle("Fusion")
    app.setStyleSheet(ESTILO)
    app.setQuitOnLastWindowClosed(False)
    j = Janela()
    srv.newConnection.connect(j.mostrar_janela)
    if QSystemTrayIcon.isSystemTrayAvailable():
        tray = QSystemTrayIcon(icone, app)
        menu = QMenu()
        def sair():
            j.sair_de_verdade = True
            app.quit()
        for texto, fn in (("Abrir", j.mostrar_janela), ("Ocultar", j.hide), ("Reconectar", j.iniciar_conexao), ("Sair", sair)):
            a = QAction(texto, menu); a.triggered.connect(fn); menu.addAction(a)
        tray.setContextMenu(menu)
        tray.activated.connect(lambda r: r == QSystemTrayIcon.ActivationReason.Trigger and
                               (j.hide() if j.isVisible() and not j.isMinimized() else j.mostrar_janela()))
        tray.show()
        j.tray = tray
    if not j.tray or not ler(ARQ_ID):               # primeiro uso: abre para colar o ID
        j.menu.setCurrentRow(10 if not ler(ARQ_ID) else 0)
        j.show()
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
