"""VW014: coleta telemetria do ESP32 e plota posicoes, PWM e calibracao por marcha.
Python 3.9+, pyserial, matplotlib. Telemetria T e referencias individuais do firmware VW014.
"""
import argparse
import csv
import json
import math
import re
import queue
import threading
import time
from datetime import datetime
from pathlib import Path

FIELDS = ['tempo_ms', 'sequencia', 'perdidas_esp', 'modo', 'marcha', 'calibrado']
for nome in ('A', 'B', 'Rot'):
    FIELDS.extend((nome + '_pos_adc', nome + '_alvo_adc', nome + '_pwm', nome + '_ativo'))

ORDEM = ('4', '3', '2', '1')
COMANDOS = set('CMD1234NPK05')


def parse_telemetria(linha):
    if not linha.startswith('T,'):
        return None
    partes = linha.strip().split(',')[1:]
    if len(partes) != len(FIELDS):
        return None
    try:
        registro = dict(zip(FIELDS, partes))
        for chave in FIELDS:
            if chave in ('modo', 'marcha'):
                continue
            registro[chave] = float(registro[chave]) if chave.endswith('_adc') else int(registro[chave])
            if not math.isfinite(registro[chave]):
                return None
        if registro['modo'] not in ('M', 'D'):
            return None
        for nome in ('A', 'B', 'Rot'):
            if not -255 <= registro[nome + '_pwm'] <= 255:
                return None
            if registro[nome + '_ativo'] not in (0, 1):
                return None
        return registro
    except (ValueError, OverflowError):
        return None


def parse_evento(linha):
    ref = re.fullmatch(r'(?:MARCHA_CALIBRADA|REF) ([1-4]) A=(\d+) B=(\d+) Rot=(\d+)', linha.strip())
    if ref:
        marcha, a, b, rot = ref.groups()
        return dict(ponto=marcha, A=int(a), B=int(b), Rot=int(rot))


def ler_eventos(log):
    pontos = {}
    if Path(log).exists():
        with Path(log).open(encoding='utf-8', errors='replace') as f:
            for linha in f:
                if linha.startswith('=== CALIBRACAO:') or linha.startswith('VW014 - BASE PI'):
                    pontos.clear()
                reg = parse_evento(linha)
                if reg:
                    pontos[reg['ponto']] = reg
    return pontos


def salvar_calibracao(path, pontos):
    dest = path.with_name(path.stem + '_calibracao.csv')
    with dest.open('w', newline='', encoding='utf-8-sig') as f:
        wr = csv.writer(f)
        wr.writerow(['marcha', 'A_adc', 'B_adc', 'Rot_adc'])
        for nome in ORDEM:
            if nome in pontos:
                p = pontos[nome]
                wr.writerow([nome, p['A'], p['B'], p['Rot']])
    return dest


def figuras(path, calibracao_json=None, titulo_exportacao=None):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    path = Path(path)
    with path.open(newline='', encoding='utf-8-sig') as f:
        dados = list(csv.DictReader(f))
    cfg = json.loads(Path(calibracao_json).read_text(encoding='utf-8')) if calibracao_json else {}
    pontos = ler_eventos(path.with_suffix('.log'))
    if pontos:
        arquivo = salvar_calibracao(path, pontos)
        print('Calibracao registrada:', arquivo)
    if dados:
        grupos = [[]]
        for linha in dados:
            if grupos[-1] and float(linha['tempo_ms']) < float(grupos[-1][-1]['tempo_ms']):
                grupos.append([])
            grupos[-1].append(linha)
        for n_ensaio, rs in enumerate(grupos, 1):
            t0 = float(rs[0]['tempo_ms'])
            t = [(float(r['tempo_ms']) - t0) / 1000 for r in rs]
            gaps = [False]
            gaps += [int(rs[i]['sequencia']) != int(rs[i-1]['sequencia']) + 1 or
                     t[i] - t[i-1] > 0.15 for i in range(1, len(rs))]
            fig, axs = plt.subplots(3, 2, figsize=(14, 9), sharex=True, layout='constrained')
            for j, m in enumerate(('A', 'B', 'Rot')):
                config = cfg.get(m)
                unidade, escala, origem = 'ADC', 1.0, 0.0
                if config:
                    if config['adc1'] == config['adc0']:
                        raise ValueError('Pontos ADC de calibracao iguais no eixo ' + m)
                    escala = (config['valor1'] - config['valor0']) / (config['adc1'] - config['adc0'])
                    origem = config['valor0'] - config['adc0'] * escala
                    unidade = config['unidade']
                pos = [float(r[m + '_pos_adc']) * escala + origem for r in rs]
                alvo = [float(r[m + '_alvo_adc']) * escala + origem
                        if int(r[m + '_ativo']) else math.nan for r in rs]
                pwm = [int(r[m + '_pwm']) for r in rs]
                for i, gap in enumerate(gaps):
                    if gap:
                        pos[i], alvo[i], pwm[i] = math.nan, math.nan, math.nan
                ax = axs[j, 0]
                ax.plot(t, pos, label='Posicao medida', linewidth=1.2)
                ax.step(t, alvo, where='post', label='Alvo ativo', linestyle='--', linewidth=1)
                ax.set(title='Posicao motor ' + m, ylabel='Posicao (' + unidade + ')')
                ax.grid(alpha=.25)
                ax.legend(loc='best')
                ax = axs[j, 1]
                ax.step(t, pwm, where='post', linewidth=1)
                ax.axhline(0, color='gray', linewidth=.7)
                ax.set(title='Acionamento ' + m, ylabel='PWM com sentido', ylim=(-275, 275))
                ax.grid(alpha=.25)
            for ax in axs[-1]:
                ax.set_xlabel('Tempo a partir do inicio do ensaio (s)')
            fig.suptitle('VW014 - Posicoes, alvos e PWM | Ensaio ' + str(n_ensaio) +
                         '\nLacunas e resets nao sao ligados por curvas')
            saida = path.with_name(path.stem + '_ensaio' + str(n_ensaio))
            if titulo_exportacao:
                fig.suptitle(titulo_exportacao)
                saida = path.parent / 'graficos'
            fig.savefig(str(saida) + '.png', dpi=200)
            fig.savefig(str(saida) + '.pdf')
            if titulo_exportacao:
                axs[0, 0].set_xlim(0, min(2, max(.01, t[-1])))
                fig.suptitle(titulo_exportacao + ' | Primeiros 2 segundos')
                fig.savefig(path.parent / 'rampa_partida.png', dpi=200)
                fig.savefig(path.parent / 'rampa_partida.pdf')
            plt.close(fig)
            print('Ensaio', n_ensaio, '|', len(rs), 'amostras |', sum(gaps), 'lacunas |',
                  'perdas reportadas:', rs[-1]['perdidas_esp'])
            print('Graficos:', saida)
    else:
        print('Sem telemetria valida para figuras de serie temporal.')

    if pontos:
        nomes = [nome for nome in ORDEM if nome in pontos]
        x = list(range(len(nomes)))
        fig, axs = plt.subplots(3, 1, figsize=(12, 9), sharex=True, layout='constrained')
        for i, campo in enumerate(('A', 'B', 'Rot')):
            valores = [pontos[nome][campo] for nome in nomes]
            axs[i].plot(x, valores, 'o-', markersize=6, label='Posicao aprendida')
            axs[i].set_ylabel(campo + ' (ADC)')
            axs[i].grid(alpha=.25)
            axs[i].legend(loc='best')
        axs[-1].set_xticks(x, nomes)
        axs[-1].set_xlabel('Referencia calibrada, na ordem do ensino')
        fig.suptitle('VW014 - Calibracao individual por marcha')
        saida = path.with_name(path.stem + '_calibracao_marchas')
        fig.savefig(str(saida) + '.png', dpi=200)
        fig.savefig(str(saida) + '.pdf')
        plt.close(fig)
        print('Figura da calibracao:', saida)
    else:
        print('Sem referencias de marcha no log; nao ha grafico de calibracao individual.')


def coletar(porta, baud, path):
    import serial

    comandos = queue.Queue()
    def teclado():
        while True:
            try:
                cmd = input().strip().upper()
            except EOFError:
                cmd = 'Q'
            comandos.put(cmd)
            if cmd == 'Q':
                break

    ser = serial.Serial(port=None, baudrate=baud, timeout=.06, write_timeout=1)
    ser.dtr = False
    ser.rts = False
    ser.port = porta
    ser.open()
    print('Conectado em', porta, '|', baud, 'baud | DTR=0 RTS=0')
    print('C=calibrar as quatro marchas; K e depois 1/2/3/4=recalibrar uma; P=posicoes')
    print('M/D=modo; 1/2/3/4/N=engate; 0=parada; Q=parar, salvar e gerar figuras')
    threading.Thread(target=teclado, daemon=True).start()
    pendente = bytearray()
    registros, eventos = 0, 0
    csv_path = Path(path)
    if csv_path.exists() or csv_path.with_suffix('.log').exists():
        raise FileExistsError('Arquivos existentes: escolha outro nome com --csv')
    try:
        with csv_path.open('x', newline='', encoding='utf-8') as out, \
                csv_path.with_suffix('.log').open('x', encoding='utf-8') as log:
            gravador = csv.DictWriter(out, fieldnames=FIELDS)
            gravador.writeheader()
            ultimo_flush = time.monotonic()
            finalizar_em = None
            while True:
                if finalizar_em is None:
                    while not comandos.empty():
                        comando = comandos.get()
                        if comando == 'Q':
                            ser.write(b'0')
                            finalizar_em = time.monotonic() + 3
                            break
                        if len(comando) == 1 and comando in COMANDOS:
                            ser.write(comando.encode('ascii'))
                        else:
                            print('Comando invalido. Para sair: Q')
                if finalizar_em is not None and time.monotonic() >= finalizar_em:
                    break
                pendente.extend(ser.read(max(1, ser.in_waiting)))
                while b'\n' in pendente:
                    linha, _, resto = pendente.partition(b'\n')
                    pendente = bytearray(resto)
                    linha = linha.decode('utf-8', errors='replace').strip()
                    log.write(linha + '\n')
                    tele = parse_telemetria(linha)
                    if tele is not None:
                        gravador.writerow(tele)
                        registros += 1
                    elif parse_evento(linha):
                        print(linha)
                        eventos += 1
                    elif not linha.startswith('T,') and linha:
                        print(linha)
                if len(pendente) > 8192:
                    pendente.clear()
                    print('AVISO: linha serial excessiva descartada.')
                if time.monotonic() - ultimo_flush >= 1:
                    out.flush()
                    log.flush()
                    ultimo_flush = time.monotonic()
    except KeyboardInterrupt:
        print('Interrompido pelo teclado; parada enviada.')
    except serial.SerialException as exc:
        print('Falha serial; dados ja recebidos foram salvos:', exc)
    finally:
        try:
            ser.write(b'0')
        except serial.SerialException:
            print('Porta indisponivel: nao foi possivel enviar parada.')
        ser.close()
    print('Amostras:', registros, '| Eventos de calibracao:', eventos, '| Arquivo:', path)


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--porta', default='COM8')
    ap.add_argument('--baud', type=int, default=115200)
    ap.add_argument('--csv')
    ap.add_argument('--plot', help='Gerar figuras de CSV existente sem abrir a porta serial')
    ap.add_argument('--calibracao', default=None, help='JSON opcional de escala ADC/unidade para os graficos')
    ap.add_argument('--sinais', default='auto', help='Mantido por compatibilidade com comandos antigos')
    args = ap.parse_args()
    destino = args.plot or args.csv or ('ensaio_' + datetime.now().strftime('%Y%m%d_%H%M%S') + '.csv')
    if not args.plot:
        coletar(args.porta, args.baud, destino)
    figuras(destino, args.calibracao)
