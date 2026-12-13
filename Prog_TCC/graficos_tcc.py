"""Exporta o ensaio armazenado no ESP32 ou gera figuras a partir do CSV do VW014."""
import argparse
import csv
import queue
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

from graficos import FIELDS, parse_telemetria, figuras


def validar(linhas):
    leitor = csv.reader(linhas)
    if next(leitor, None) != FIELDS:
        raise ValueError("Cabecalho diferente do CSV do VW014.")
    registros = []
    for campos in leitor:
        reg = parse_telemetria("T," + ",".join(campos))
        if reg is None or reg['tempo_ms'] < 0 or (registros and (
                reg['tempo_ms'] <= registros[-1]['tempo_ms'] or
                reg['sequencia'] <= registros[-1]['sequencia'])):
            raise ValueError(f"Amostra invalida na linha {leitor.line_num}.")
        registros.append(reg)
    if not registros:
        raise ValueError("Ensaio vazio.")
    return registros


def receber(porta, baud):
    import serial
    fila = queue.Queue()

    def teclado():
        for linha in sys.stdin:
            fila.put(linha.strip().upper())
        fila.put('Q')

    with serial.Serial(port=None, baudrate=baud, timeout=.1, write_timeout=1) as ser:
        ser.port = porta
        ser.dtr = ser.rts = False
        ser.open()
        print("C calibra | G arma a captura | D inicia o modo automatico | 1–4/N manual")
        print("0 para e congela | E exporta | Q sai. Digite um comando e Enter.")
        threading.Thread(target=teclado, daemon=True).start()
        total = None
        linhas = []
        eventos = []
        pendente = bytearray()
        try:
            while True:
                while not fila.empty():
                    cmd = fila.get()
                    if cmd == 'Q':
                        raise KeyboardInterrupt
                    if total is not None:
                        print("Aguarde o fim da transferencia.")
                    elif len(cmd) == 1 and cmd in 'CMD1234NKP05GE':
                        ser.write(cmd.encode('ascii'))
                    else:
                        print("Comando invalido.")
                dados = ser.read(ser.in_waiting or 1)
                if dados:
                    ultimo_dado = time.monotonic()
                elif total is not None and time.monotonic() - ultimo_dado > 3:
                    total = None
                    linhas.clear()
                    pendente.clear()
                    print("Transferencia interrompida. Repita E.")
                pendente.extend(dados)
                while b'\n' in pendente:
                    raw, _, pendente = pendente.partition(b'\n')
                    linha = raw.decode('utf-8', errors='replace').strip()
                    if linha.startswith("TCC_CSV_INICIO,"):
                        n = linha.split(',')[-1]
                        total = int(n) if n.isascii() and n.isdigit() and len(n)<=5 and 0<int(n)<=3000 else None
                        linhas = []
                        print("Recebendo", total, "amostras." if total else "— repita E.")
                    elif total is not None and (linha.startswith("TCC_CSV_FIM,") or linha.startswith("T,")):
                        try:
                            if linha != f"TCC_CSV_FIM,{total}" or len(linhas) != total + 1:
                                raise ValueError("Contagem incompleta.")
                            return validar(linhas), eventos
                        except ValueError as exc:
                            print(exc, "Repita E na mesma conexao.")
                            total = None
                            linhas.clear()
                    elif total is not None:
                        if len(linhas) <= total:
                            linhas.append(linha)
                        else:
                            total = None
                            print("Excesso de linhas. Repita E.")
                    elif linha and not linha.startswith('T,'):
                        eventos.append(linha)
                        print(linha)
        finally:
            ser.write(b'0')


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    origem = ap.add_mutually_exclusive_group(required=True)
    origem.add_argument('--porta')
    origem.add_argument('--entrada', type=Path)
    ap.add_argument('--baud', type=int, default=115200)
    ap.add_argument('--saida', type=Path)
    ap.add_argument('--titulo', default='VW014 | Ensaio de troca de marchas')
    args = ap.parse_args()
    if args.porta:
        dados, eventos = receber(args.porta, args.baud)
    else:
        with args.entrada.open(encoding='utf-8-sig', newline='') as f:
            dados = validar(f)
        log = args.entrada.with_suffix('.log')
        eventos = log.read_text(encoding='utf-8', errors='replace').splitlines() if log.exists() else []
    pasta = args.saida or Path('resultado_' + datetime.now().strftime('%Y%m%d_%H%M%S'))
    if pasta.is_dir() and any(pasta.iterdir()):
        pasta /= datetime.now().strftime('ensaio_%Y%m%d_%H%M%S_%f')
    pasta.mkdir(parents=True, exist_ok=True)
    destino = pasta / 'ensaio.csv'
    with destino.open('x', newline='', encoding='utf-8') as f:
        wr = csv.DictWriter(f, fieldnames=FIELDS)
        wr.writeheader()
        wr.writerows(dados)
    if eventos:
        destino.with_suffix('.log').write_text('\n'.join(eventos)+'\n', encoding='utf-8')
    print(len(dados), 'amostras salvas em', destino.resolve())
    figuras(destino, titulo_exportacao=args.titulo)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        sys.exit("Captura encerrada.")
    except (OSError, ValueError, ImportError) as erro:
        sys.exit(str(erro))
