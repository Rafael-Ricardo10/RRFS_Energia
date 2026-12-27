"""RRFS Energia - cliente Android. Usa o mesmo rede.py e cripto_l2.py do desktop."""
import os
from kivy.app import App
from kivy.clock import Clock
from kivy.core.clipboard import Clipboard
from kivy.graphics import Color, Line, Triangle
from kivy.lang import Builder
from kivy.uix.widget import Widget
import cripto_l2 as L
from rede import Conexao


def porcentagens(painel, casa, bat):
    """+ fornece/carrega, - consome/descarrega. Base: toda a energia disponível."""
    total = max(painel + max(-bat, 0), casa + max(bat, 0))
    if total <= 0.15:
        return 0, 0, 0
    return 100 * painel / total, -100 * casa / total, 100 * bat / total


class Fluxo(Widget):
    """Setas na direção da energia. Corrente positiva da bateria = carregando."""
    a = (0, 0, 0)
    fase = 0.0

    def __init__(self, **kw):
        super().__init__(**kw)
        Clock.schedule_interval(self.desenhar, 1 / 25)

    def mostrar(self, painel, casa, bat):
        self.a = (painel, casa, bat)

    def desenhar(self, _):
        painel, casa, bat = self.a
        self.fase = (self.fase + 0.02) % 1
        self.canvas.clear()
        cx, cy = self.center_x, self.center_y
        with self.canvas:
            for amp, ponto, entra, cor in (
                    (painel, (self.x + 30, cy + 50), True, (1, .78, .24)),
                    (casa, (self.right - 30, cy + 50), False, (.31, .76, .97)),
                    (bat, (cx, self.y + 10), bat < 0, (.35, .85, .55))):
                ativo = abs(amp) > 0.15
                Color(*(cor if ativo else (.3, .3, .3)))
                Line(points=[*ponto, cx, cy], width=3)
                if not ativo:
                    continue
                de, para = (ponto, (cx, cy)) if entra else ((cx, cy), ponto)
                dx, dy = para[0] - de[0], para[1] - de[1]
                n = max((dx * dx + dy * dy) ** .5, 1)
                ux, uy = dx / n, dy / n
                for k in range(3):                       # setas em movimento
                    t = (self.fase + k / 3) % 1
                    px, py = de[0] + dx * t, de[1] + dy * t
                    Triangle(points=[px, py, px - ux * 30 - uy * 16, py - uy * 30 + ux * 16,
                                     px - ux * 30 + uy * 16, py - uy * 30 - ux * 16])


TELA = """
#:import dp kivy.metrics.dp
<Button>:
    size_hint_y: None
    height: dp(48)
<Label>:
    text_size: self.width, None
    halign: 'center'
<Texto@Label>:
    size_hint_y: None
    height: self.texture_size[1] + dp(12)
TabbedPanel:
    do_default_tab: False
    tab_width: self.width / 3
    TabbedPanelItem:
        text: 'Painel'
        ScrollView:
            BoxLayout:
                orientation: 'vertical'
                size_hint_y: None
                height: self.minimum_height
                padding: dp(12)
                Texto:
                    id: estado
                    text: 'Desconectado'
                Texto:
                    id: fontes
                Fluxo:
                    id: fluxo
                    size_hint_y: None
                    height: dp(200)
                Texto:
                    id: bateria
                Texto:
                    id: outros
    TabbedPanelItem:
        text: 'Controle'
        BoxLayout:
            orientation: 'vertical'
            padding: dp(12)
            spacing: dp(8)
            Texto:
                text: 'Cargas externas'
            Button:
                text: 'Claridade: ligar/desligar automático'
                on_release: app.carga('c')
            Button:
                text: 'Jardim: ativar/desativar'
                on_release: app.carga('j')
            Button:
                text: 'Fonte: ativar/desativar'
                on_release: app.carga('f')
            Texto:
                text: 'Reserva da bateria: %d%%' % reserva.value
            Slider:
                id: reserva
                min: 0
                max: 50
                step: 1
                size_hint_y: None
                height: dp(48)
            Button:
                text: 'Salvar reserva'
                on_release: app.acao('bateria', {'acao': 'protecao', 'reserva': str(int(reserva.value))})
            Widget:
    TabbedPanelItem:
        text: 'Conexão'
        BoxLayout:
            orientation: 'vertical'
            padding: dp(12)
            spacing: dp(8)
            TextInput:
                id: ident
                hint_text: 'ID do sistema'
                size_hint_y: None
                height: dp(120)
            Button:
                text: 'Colar ID'
                on_release: app.colar()
            Button:
                text: 'Salvar e conectar'
                on_release: app.conectar()
            Texto:
                id: codigo
            Button:
                text: 'Atualizar o sistema (ESP32)'
                on_release: app.confirmar_atualizacao(self)
            Texto:
                id: aviso
            Widget:
"""


class RRFS(App):
    title = "RRFS Energia"
    con = None
    certeza = False

    def build(self):
        return Builder.load_string(TELA)

    def on_start(self):
        for p in ("identidade", "config"):
            os.makedirs(os.path.join(self.user_data_dir, p), exist_ok=True)
        self.arq = os.path.join(self.user_data_dir, "identidade", "sistema.id")
        if os.path.exists(self.arq):
            with open(self.arq) as f:
                self.root.ids.ident.text = f.read()
            self.conectar()

    def on_pause(self):
        return True

    def colar(self):
        self.root.ids.ident.text = Clipboard.paste().strip()

    def conectar(self):
        ident = self.root.ids.ident.text.strip()
        if not L.separar_id_rrfs(ident):
            self.root.ids.aviso.text = "ID inválido"
            return
        with open(self.arq, "w") as f:
            f.write(ident)
        if self.con:
            self.con.parar()
        self.con = Conexao(self.user_data_dir, ident, "",
                           lambda t, d: Clock.schedule_once(lambda _: self.evento(t, d)))
        self.root.ids.codigo.text = "Meu código (aceite no painel): " + self.con.pub[:8].hex()
        self.con.start()

    def acao(self, nome, args=None):
        if self.con:
            self.con.pedir(nome, args, acao=True, depois=("config_ler",))

    def carga(self, a):
        self.acao("controle", {"acao": "ilum_toggle_" + a})

    def confirmar_atualizacao(self, botao):
        if not self.certeza:
            self.certeza = True
            botao.text = "Toque de novo para confirmar"
            return
        self.certeza = False
        botao.text = "Atualizar o sistema (ESP32)"
        self.acao("atualizar_esp")

    def evento(self, tipo, d):
        ids = self.root.ids
        if tipo == "estado":
            ids.estado.text = d[0]
            if d[1]:
                self.con.pedir("config_ler")
        elif tipo == "msg":
            ids.aviso.text = str(d)
        elif tipo == "resp" and d[0] == "config_ler":
            ids.reserva.value = float(d[1].get("reserva", 0))
            ids.aviso.text = f"Versão do sistema: {d[1].get('fw', '?')}\n{d[1].get('ota', '')}"
        elif tipo == "status":
            g = lambda k: d.get(k, 0)
            pp, pc, pb = porcentagens(g("ip"), g("ic"), g("ib"))
            ids.fontes.text = (f"Painel {g('ip'):.1f} A ({pp:+.0f}%)  |  Casa {g('ic'):.1f} A ({pc:+.0f}%)\n"
                               f"Bateria {pb:+.0f}%")
            ids.fluxo.mostrar(g("ip"), g("ic"), g("ib"))
            ids.bateria.text = (f"Bateria {g('soc'):.0f}%  |  {g('ib'):.1f} A  |  {g('v_banco'):.2f} V\n"
                                f"Restam {g('cap_banco') * g('soc') / 100:.0f} de {g('cap_banco'):.0f} Ah")
            cargas = [n for n, k in (("Claridade", "le"), ("Jardim", "lj"), ("Fonte", "fo")) if g(k)]
            ids.outros.text = (f"Inversor: {'LIGADO' if g('inva') else 'desligado'}\n"
                               f"Cargas externas: {', '.join(cargas) or 'todas desligadas'}")


if __name__ == "__main__":
    RRFS().run()
