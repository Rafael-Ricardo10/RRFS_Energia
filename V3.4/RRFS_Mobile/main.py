"""RRFS Energia - cliente Android e iPhone (Flet). Usa o rede.py e cripto_l2.py do desktop."""
import asyncio, json, os, queue, re, ssl, time, urllib.request
import certifi
import flet as ft
import flet.canvas as cv
import cripto_l2 as L
from rede import Conexao
try:                                    # leitor de QR (câmera): só existe no app compilado
    from flet_barcode_scanner import BarcodeFormat, BarcodeScanner
except ImportError:
    BarcodeScanner = None

CARD = "#1b1f27"


def porcentagens(painel, casa, bat):
    total = max(painel + max(-bat, 0), casa + max(bat, 0))
    if total <= 0.15:
        return 0, 0, 0
    return 100 * painel / total, -100 * casa / total, 100 * bat / total


def fluxo(painel, casa, bat, fase):
    nos = (("Painel", painel, (55, 45), True, "#ffc83d"),
           ("Casa", casa, (285, 45), False, "#4fc3f7"),
           ("Bateria", bat, (170, 165), bat < 0, "#59d98c"))
    formas = []
    for (nome, amp, pos, entra, cor), pct in zip(nos, porcentagens(painel, casa, bat)):
        ativo = abs(amp) > 0.15
        linha = ft.Paint(color=cor if ativo else "#555555", stroke_width=3)
        formas.append(cv.Line(*pos, 170, 45, paint=linha))
        if ativo:
            de, para = (pos, (170, 45)) if entra else ((170, 45), pos)
            dx, dy = para[0] - de[0], para[1] - de[1]
            n = max((dx * dx + dy * dy) ** .5, 1)
            ux, uy = dx / n, dy / n
            for k in range(3):
                t = (fase + k / 3) % 1
                x, y = de[0] + dx * t, de[1] + dy * t
                for lado in (6, -6):
                    formas.append(cv.Line(x, y, x - ux * 9 - uy * lado, y - uy * 9 + ux * lado, paint=linha))
        formas.append(cv.Rect(pos[0] - 52, pos[1] - 28, 104, 56, border_radius=10, paint=ft.Paint(color=CARD)))
        sinal = f"{pct:+.0f}%" if round(pct) else "0%"
        formas.append(cv.Text(pos[0], pos[1], f"{nome}\n{abs(amp):.1f} A  {sinal}", alignment=ft.Alignment.CENTER,
                              text_align=ft.TextAlign.CENTER, style=ft.TextStyle(size=12, color=cor)))
    return formas


API = "https://api.github.com/repos/Rafael-Ricardo10/RRFS_Energia"
RELES = (("inv_inva", "Inversor"), ("inv_lamp", "Claridade"), ("inv_jard", "Jardim"), ("inv_fonte", "Fonte"))


def github(caminho):
    ctx = ssl.create_default_context(cafile=certifi.where())
    with urllib.request.urlopen(API + caminho, timeout=15, context=ctx) as r:
        return json.load(r)


def versao(v):
    return tuple(int(x) for x in re.findall(r"\d+", str(v)))


def ultima_versao():
    """-> (versão, descrição do commit) do binário mais novo em Update_Copilado."""
    nomes = [m for x in github("/contents/Update_Copilado") if (m := re.match(r"RRFS_Energia_V([\d.]+)\.bin$", x["name"]))]
    m = max(nomes, key=lambda m: versao(m[1]))
    c = github("/commits?per_page=1&path=Update_Copilado/" + m[0])
    return m[1], c[0]["commit"]["message"][:1000]


async def main(page: ft.Page):
    page.title, page.theme_mode, page.scroll = "RRFS Energia", ft.ThemeMode.DARK, ft.ScrollMode.AUTO
    pasta = os.getenv("FLET_APP_STORAGE_DATA", os.path.abspath("dados"))
    for p in ("identidade", "config"):
        os.makedirs(os.path.join(pasta, p), exist_ok=True)
    arq = os.path.join(pasta, "identidade", "sistema.id")
    eventos, con, amp, st, resp, campos, txt = queue.Queue(), None, [0, 0, 0], {}, {}, {}, {}
    pagina, dia, ligado = "Painel", None, False
    area = ft.Clipboard()

    def T(chave):
        txt[chave] = ft.Text("--", selectable=True)
        return txt[chave]

    def F(chave, rotulo, opcoes=None, senha=False):
        if opcoes:
            campos[chave] = ft.Dropdown(label=rotulo, width=340, options=[ft.dropdown.Option(k, n) for k, n in opcoes])
        else:
            campos[chave] = ft.TextField(label=rotulo, password=senha, can_reveal_password=senha)
        return campos[chave]

    def V(chave):
        return (campos[chave].value or "").strip()

    def B(texto, f):
        return ft.FilledButton(texto, on_click=f, width=340)

    def avisar(t):
        aviso.value = t

    def confirmar(titulo, f):
        def sim(_):
            page.pop_dialog()
            f()
        page.show_dialog(ft.AlertDialog(modal=True, content=ft.Text(titulo, selectable=True), scrollable=True, actions=[
            ft.TextButton("Cancelar", on_click=lambda _: page.pop_dialog()), ft.TextButton("Confirmar", on_click=sim)]))

    def enviar(nome, args=None, depois=()):
        if con and ligado:
            con.pedir(nome, args, acao=True, depois=depois)
        else:
            avisar("Sem conexão com o sistema.")

    def A(texto, nome, args=None, depois=("config_ler",), pergunta=None):
        def clicar(_):
            f = lambda: enviar(nome, args() if callable(args) else args, depois)
            confirmar(pergunta, f) if pergunta else f()
        return B(texto, clicar)

    def C(texto, acao, extra=lambda: {}, cmd="controle", depois=("config_ler",), pergunta=None):
        return A(texto, cmd, lambda: {"acao": acao, **extra()}, depois, pergunta)

    def lista(chave, linhas):
        txt[chave].value = "\n".join(linhas) or "sem dados"

    def barras(chave, pares):
        topo = max([v for _, v in pares] + [0.001])
        txt[chave].controls = [ft.Column([ft.Text(f"{n}: {v:.1f}", size=12), ft.ProgressBar(value=max(v, 0) / topo)], spacing=2)
                               for n, v in pares]

    def G(chave):
        txt[chave] = ft.Column()
        return txt[chave]

    def conectar(_=None):
        nonlocal con, ligado
        if not L.separar_id_rrfs(V("id")):
            return avisar("ID inválido")
        with open(arq, "w") as f:
            f.write(V("id"))
        if con:
            con.parar()
        ligado = False
        resp.clear()
        con = Conexao(pasta, V("id"), V("ip"), lambda t, d: eventos.put((t, d)))
        codigo.value = "Meu código (aceite no painel): " + con.pub[:8].hex()
        con.start()

    async def colar(_):
        campos["id"].value = (await area.get() or "").strip()
        page.update()

    async def escanear(_):
        if not leitor:
            return avisar("Este aparelho não tem o leitor de QR. Use Colar ID.")
        aviso.value = ""
        try:
            # devolve o texto lido ("" se o usuário fechar a câmera)
            valor = (await leitor._invoke_method("start", timeout=180) or "").strip()
        except Exception as e:
            avisar(f"Não consegui abrir a câmera: {e}")
        else:
            if valor and not L.separar_id_rrfs(valor):
                avisar("Esse QR code não é o ID do RRFS Energia.")
            elif valor:
                campos["id"].value = valor
                conectar()
                avisar("QR lido. Agora aceite este celular na página do sistema.")
        page.update()

    async def atualizar(_):
        atual = resp.get("config_ler", {}).get("fw")
        if not (ligado and atual):
            return avisar("Conecte ao sistema e aguarde a versão.")
        try:
            nova, notas = await asyncio.to_thread(ultima_versao)
        except Exception as e:
            avisar(f"Não consegui consultar o GitHub: {e}")
        else:
            if versao(nova) <= versao(atual):
                avisar(f"O sistema (ESP32) já está atualizado: versão {atual}.")
            else:
                confirmar(f"Atualizar o ESP32 para {nova}?\n\n{notas}", lambda: enviar("atualizar_esp"))
        page.update()

    def ver_dia(e):
        nonlocal dia
        dia = e.control.data
        con.pedir("dia", {"i": str(dia)})

    def procurar(_):
        enviar("bms_scan")
        page.run_task(depois_scan)

    async def depois_scan():
        await asyncio.sleep(8)
        con and con.pedir("bms_lista")

    aviso, codigo = ft.Text(color="#ffc83d"), ft.Text(selectable=True)
    estado = ft.Text("Desconectado", weight=ft.FontWeight.BOLD)
    tela = cv.Canvas(width=340, height=200)
    soc = ft.ProgressBar(value=0, color="#59d98c")
    sn = (("0", "Normal"), ("1", "Invertido"))
    leitor = None
    if BarcodeScanner and page.platform in (ft.PagePlatform.ANDROID, ft.PagePlatform.IOS):
        leitor = BarcodeScanner(formats=[BarcodeFormat.QR], overlay_title="Aponte para o QR code do sistema")
    paginas = {
        "Painel": ([tela, soc, T("status"), T("previsao"), T("plano")], ["plano", "previsao_ler"]),
        "Bateria": ([F("modo", "Ligação", (("1", "Uma bateria"), ("2", "Paralelo"), ("3", "Série"), ("4", "Série e paralelo"))),
                     F("nS", "Em série"), F("nP", "Em paralelo"),
                     C("Salvar banco", "config_banco", lambda: {"modo": V("modo"), "nS_serie": V("nS"), "nP_paralelo": V("nP"),
                                                               "nS_completo": V("nS"), "nP_completo": V("nP")}, "bateria"),
                     F("reserva", "Reserva mínima (%)"), C("Salvar reserva", "protecao", lambda: {"reserva": V("reserva")}, "bateria"),
                     T("bms"), F("mac", "MAC do BMS"), C("Salvar MAC", "salvar_mac", lambda: {"mac": V("mac")}, "bms"),
                     C("Reconectar", "reconectar", cmd="bms"), C("Desconectar", "desconectar", cmd="bms"),
                     C("Remover BMS", "limpar", cmd="bms", pergunta="Remover o BMS?"), B("Procurar BMS", procurar), G("achados")],
                    ["config_ler"]),
        "Controle": ([T("ilum")] + [C(f"{n}: ativar/desativar", "ilum_toggle_" + a, depois=("config_ler", "iluminacao"))
                                    for n, a in (("Claridade", "c"), ("Jardim", "j"), ("Fonte", "f"))] +
                     [F("hc", "Claridade desliga (HH:MM)"), C("Salvar horário", "ilum_hc", lambda: {"hc": V("hc")}),
                      F("jh", "Jardim desliga (hora)"), C("Salvar hora", "ilum_jh", lambda: {"jh": V("jh")}),
                      F("lim_lamp", "SOC mínimo da claridade (%)"), C("Salvar SOC", "lim_lamp", lambda: {"lim_lamp": V("lim_lamp")}),
                      C("Medir consumo agora", "ilum_cal", depois=("iluminacao",))] +
                     [F(c, "Relé " + n, sn) for c, n in RELES] +
                     [C("Salvar inversão", "reles", lambda: {c: V(c) for c, _ in RELES}, pergunta="Aplicar a inversão dos relés?")] +
                     [A(f"Testar {n} por 7 s", "rele_teste", {"k": str(k)}, (), f"Ligar o relé {n} por 7 s?") for k, (_, n) in enumerate(RELES)] +
                     [C("Entrar no modo teste", "entrar_teste", pergunta="O monitor automático fica suspenso. Continuar?"),
                      C("Sair do modo teste", "sair_teste")] +
                     [C(f"{'Ligar' if on == '1' else 'Desligar'} {n} (teste)", "teste_rele", lambda k=k, on=on: {"k": str(k), "on": on}, depois=())
                      for k, (_, n) in enumerate(RELES) for on in ("1", "0")], ["config_ler", "iluminacao"]),
        "Sensores": ([F("lim_ac", "Limiar AC (50 a 2000 mV)"), C("Salvar limiar", "lim_ac", lambda: {"lim_ac": V("lim_ac")}),
                      T("calib"), C("Iniciar calibração", "iniciar", cmd="calib", depois=("calib_ler",), pergunta="O inversor será desligado. Iniciar?"),
                      C("Cancelar calibração", "cancelar", cmd="calib", depois=("calib_ler",))], ["config_ler", "calib_ler"]),
        "Previsão": ([F("lat", "Latitude"), F("lon", "Longitude"), F("kw", "Painéis (kW)"), F("ctrl_a", "Controlador (A, 0 = sem limite)"),
                      F("ativa", "Ativa", (("1", "Sim"), ("0", "Não"))),
                      C("Salvar", "config_prev", lambda: {"lat": V("lat"), "lon": V("lon"), "painel_kw": V("kw"), "ctrl_a": V("ctrl_a"), "ativa": V("ativa")}, "previsao"),
                      C("Buscar agora", "buscar_agora", cmd="previsao", depois=("previsao_ler", "prevstat")),
                      C("Zerar calibração", "reset_calib_prev", cmd="previsao", depois=("prevstat",), pergunta="Zerar a calibração?"),
                      T("prevstat"), ft.Text("Próximos dias (Ah), começando hoje"), G("g_prev")], ["config_ler", "previsao_ler", "prevstat"]),
        "Histórico": ([T("totais"), G("dias"), T("horas"),
                       C("Apagar histórico e padrões", "reset_historico", lambda: {"confirmar": "SIM"}, "config", ("historico",),
                         "Apagar TODO o histórico? Não há como desfazer.")], ["historico"]),
        "Padrões": ([T("padroes")], ["padroes"]),
        "Saúde": ([T("saude"), ft.Text("Resistência interna (mΩ)"), G("g_ri"), T("cap"), F("nom", "Capacidade nominal (Ah, 0 = BMS)"),
                   C("Salvar", "nominal", lambda: {"nom": V("nom")}, "saude", ("config_ler", "saude_ler")),
                   C("Nova referência de resistência", "reset_ri", cmd="saude", depois=("saude_ler",), pergunta="Medir nova referência?"),
                   C("Apagar medidas", "reset_saude", cmd="saude", depois=("saude_ler", "saude_hist"), pergunta="Apagar as medidas?")],
                  ["saude_ler", "saude_hist"]),
        "Logs": ([T("logs")], ["logs"]),
        "Sistema": ([F("fuso_h", "Fuso (horas)"), F("fuso_m", "Fuso (minutos)"),
                     C("Salvar fuso", "fuso", lambda: {"fuso_h": V("fuso_h"), "fuso_m": V("fuso_m")}, "config"),
                     C("Usar a hora do celular", "hora_manual", lambda: {"dh": time.strftime("%Y-%m-%dT%H:%M")}, "config", ()),
                     C("Sincronizar pela internet", "ntp_agora", cmd="config", depois=()),
                     F("pass_atual", "Senha atual", senha=True), F("pass_nova", "Nova senha", senha=True), F("pass_conf", "Repita", senha=True),
                     C("Trocar senha", "senha", lambda: {c: V(c) for c in ("pass_atual", "pass_nova", "pass_conf")}, "config", ()),
                     A("Reiniciar o ESP32", "reiniciar", None, (), "Reiniciar o sistema de energia?")], ["config_ler"]),
        "Conexão": (([leitor, B("📷 Escanear QR code", escanear)] if leitor else []) +
                    [F("id", "ID do sistema", senha=True), B("Colar ID", colar), F("ip", "IP fixo (opcional)"),
                     B("Salvar e conectar", conectar), codigo, T("fw"), B("Atualizar o sistema (ESP32)", atualizar),
                     ft.Text("https://github.com/Rafael-Ricardo10/RRFS_Energia", selectable=True)], []),
    }
    colunas = {n: ft.Column(c, visible=n == pagina) for n, (c, _) in paginas.items()}

    def pedir_pagina():
        if con and ligado:
            for t in paginas[pagina][1]:
                con.pedir(t)

    def abrir(e):
        nonlocal pagina
        pagina = e.control.data
        for n, col in colunas.items():
            col.visible = n == pagina
        for t in paginas[pagina][1]:
            c = con and con.cache(t)
            c and mostrar(t, c["d"])
        pedir_pagina()
        page.update()

    def mostrar(k, d):
        if not isinstance(d, dict):
            return
        resp[k] = d
        if k == "config_ler":
            b, il, pv = d["banco"], d["ilum"], d["prev"]
            valores = {**b, **{c: d[c] for c in ("reserva", "lim_lamp", "lim_ac", "nom", "fuso_h", "fuso_m")},
                       "mac": d["bms_mac"], "hc": il["hc"], "jh": il["jh"], **pv, "ativa": int(pv["ativa"]), **d["reles"]}
            for c, val in valores.items():
                if c in campos:
                    campos[c].value = str(int(val) if isinstance(val, bool) else val)
            txt["fw"].value = f"Versão do sistema: {d.get('fw', '?')}\n{d.get('ota', '')}"
        elif k == "plano":
            txt[k].value = (f"Planejador: mínimo {d['s_min']:.0f}% | margem {d['margem']:.1f} Ah | redução {d['red_a']:.1f} A | "
                            f"base {d['cons_a']:.1f} A" + (" | sobra solar" if d["sobra"] else ""))
        elif k == "previsao_ler":
            if not d.get("valido"):
                txt["previsao"].value = "Previsão: sem dados"
                return barras("g_prev", [])
            dias = d["dias"][d.get("hoje", 0):]
            barras("g_prev", [(time.strftime("%d/%m", time.localtime(time.time() + 86400 * i)), v) for i, v in enumerate(dias)])
            h = d.get("hora", 0)
            prox = [f"{(h + i) % 24:02d}h {a:.1f}" for i, a in enumerate(d.get("prox", [])) if a >= 0.05][:6]
            txt["previsao"].value = (f"Amanhã {dias[1] if len(dias) > 1 else 0:.1f} Ah\nPróximas horas com sol (Ah): "
                                     + (" · ".join(prox) or "nenhuma"))
        elif k == "iluminacao":
            lista("ilum", [f"{n}: {'desativada' if not d['on'][i] else 'LIGADA' if d['rele'][i] else 'desligada (' + str(d['mot'][i]) + ')'}"
                           f" | {d['a'][i]:.2f} A | {d['ah_dia'][i]:.1f} Ah/dia" for i, n in enumerate(("Claridade", "Jardim", "Fonte"))])
        elif k == "calib_ler":
            txt["calib"].value = f"Fase {d['fase']}: {d['msg']} | painel {d['ip']:.2f} A, bateria {d['ib']:.2f} A | resta {d['rest']} s"
        elif k == "bms_lista":
            txt["achados"].controls = [ft.TextButton(f"{i['nome']} {i['mac']} ({i['rssi']} dBm)", data=i["mac"],
                                       on_click=lambda e: setattr(campos["mac"], "value", e.control.data)) for i in d["itens"]]
        elif k == "prevstat":
            txt[k].value = (f"Acerto diário {d['acc']:.0f}% ({d['n']} dias) | por hora {d['hacc']:.0f}% | fator {d['fator']:.3f}"
                            if d["acc"] >= 0 else "Acerto: ainda coletando dados")
        elif k == "historico":
            t = d["total"]
            txt["totais"].value = f"Totais (Ah): painel {t['painel']:.0f} | casa {t['casa']:.0f} | carregou {t['carga']:.0f} | cedeu {t['desc']:.0f}"
            txt["dias"].controls = [ft.OutlinedButton(f"{x['d']}: painel {x['painel']} | casa {x['casa']} | +{x['carga']} -{x['desc']}",
                                    data=x["i"], on_click=ver_dia, width=340) for x in d["dias"]]
        elif k == f"dia_{dia}" and "horas" in d:
            lista("horas", ["Hora: painel/casa/carga/descarga (Ah), base (A)"] +
                  [f"{h:02d}h: {'/'.join(map(str, l[:4]))}, {'--' if l[4] < 0 else l[4]}" for h, l in enumerate(d["horas"]) if any(l[:4])] +
                  ["Consumos fortes: início, s, A, pico, solar %"] +
                  [f"{e[0] // 60:02d}:{e[0] % 60:02d}  " + "  ".join(map(str, e[1:])) for e in d["eventos"]])
        elif k == "padroes":
            lista(k, [f"Aprendido com {d['dias']} dia(s), {d['horas']} h | eventos hoje {d.get('hoje', 0)}"] +
                  [f"\n{p['a']} A (pico {p['pico']}) | {p['ah']} Ah por vez | {p['por_dia']} vezes/dia, hoje {p['feitos']}\n"
                   f"duração {p['dur']} | horários {p['horarios']} | próximas {p['proximas']}" for p in d["lista"]])
        elif k == "saude_ler":
            txt["saude"].value = (f"Geral: {d['g_txt']}\nResistência: {d['r_txt']} ({d['ri']:.1f} mΩ, ref. {d['ri_base']:.1f})\n"
                                  f"Capacidade: {d['c_txt']} ({d['soh']:.0f}%, {d['cap_med']:.0f} de {d['cap_nom']:.0f} Ah)")
        elif k == "saude_hist":
            barras("g_ri", [(f"{a:02d}/{b:02d}", c) for a, b, c in d["ri"]])
            lista("cap", [f"{a:02d}/{b:02d}: janela {j}% | {ah} Ah | SOH {round(100 * ah / n) if n > 1 else '--'}%" for a, b, j, ah, n in d["cap"]])
        elif k == "logs":
            txt[k].value = d["texto"]

    def status():
        g = lambda k: st.get(k, 0)
        amp[:] = g("ip"), g("ic"), g("ib")
        soc.value = g("soc") / 100
        ativos = [n for n, k in (("Claridade", "le"), ("Jardim", "lj"), ("Fonte", "fo")) if g(k)]
        tempo = f"{g('tempo_h')}h {g('tempo_m'):02d}min" if g("tempo_val") else "--"
        lista("status", [f"Painel {g('ip'):.1f} A ({g('wp'):.0f} W) | Casa {g('ic'):.1f} A ({g('wc'):.0f} W)",
                         f"Bateria {g('soc'):.0f}% | {g('ib'):.1f} A | restam {g('cap_banco') * g('soc') / 100:.0f} de {g('cap_banco'):.0f} Ah",
                         f"Banco {g('v_banco'):.2f} V | {g('nS')}S {g('nP')}P | {g('ciclos')} ciclos",
                         f"Autonomia {tempo} {'para carregar' if g('tempo_carg') else 'até a reserva'}" + (" | PROTEÇÃO ATIVA" if g("prot") else ""),
                         f"Inversor {'LIGADO' if g('inva') else 'desligado'} | AC {g('ac_baixa_mv'):.0f} mV | falhas {g('fal_baixa')}",
                         f"Cargas externas: {', '.join(ativos) or 'todas desligadas'}",
                         f"{g('data_hora')} | RAM {g('ram'):.0f} KB" + (" | MODO TESTE" if g("modo_teste") else "")])
        txt["bms"].value = f"BMS {g('ble_str')} | {g('bms_tensao'):.2f} V | {g('bms_corr'):.1f} A | {g('bms_cap')} Ah"

    menu = ft.Row([ft.TextButton(n, data=n, on_click=abrir) for n in paginas], scroll=ft.ScrollMode.AUTO)
    page.add(ft.SafeArea(ft.Column([estado, menu, aviso, *colunas.values()])))
    if os.path.exists(arq):
        with open(arq) as f:
            campos["id"].value = f.read()
        conectar()

    fase, relogio = 0.0, time.time()
    while True:
        while not eventos.empty():
            tipo, d = eventos.get()
            if tipo == "estado":
                estado.value, ligado = d
                if ligado:
                    con.pedir("config_ler")
                    pedir_pagina()
            elif tipo == "msg":
                avisar(str(d))
            elif tipo == "resp":
                mostrar(*d)
            elif tipo == "status":
                st.update(d)
                status()
        if time.time() - relogio > 5:
            relogio = time.time()
            if pagina in ("Painel", "Sensores"):
                pedir_pagina() if pagina == "Painel" or resp.get("calib_ler", {}).get("fase") else None
        fase = (fase + 0.04) % 1
        tela.shapes = fluxo(*amp, fase)
        page.update()
        await asyncio.sleep(0.08)


ft.run(main)
