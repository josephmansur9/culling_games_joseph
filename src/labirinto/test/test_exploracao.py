"""Testes da exploracao (rodam sem o simulador).

Um "robo de mentira" anda pelos mapas CSV do jogo seguindo as mesmas regras
do simulador, e o Explorador so recebe as leituras dos 8 sensores.

    cd ~/culling_games/src/labirinto && python -m pytest test -v
"""

import csv
from pathlib import Path

import pytest

from labirinto.busca import ALGORITMOS, DIRECOES, PAREDE, encontrar
from labirinto.exploracao import ALVO, SENSORES, Explorador, mapa_para_grid, somar

PASTA_MAPAS = Path(__file__).resolve().parents[2] / 'cg' / 'maps'


def carregar_mapa(caminho):
    with open(caminho) as arquivo:
        return [linha for linha in csv.reader(arquivo) if linha]


def explorar_offline(grid):
    """Roda o Explorador num grid real, como se fosse o simulador."""
    real = encontrar(grid, 'r')
    explorador = Explorador()
    while True:
        if explorador.precisa_ler():
            leitura = {nome: grid[real[0] + d[0]][real[1] + d[1]] for nome, d in SENSORES.items()}
            explorador.anotar(leitura)
        direcao = explorador.proxima_direcao()
        if direcao is None:
            return explorador, real
        destino = somar(real, DIRECOES[direcao])
        assert grid[destino[0]][destino[1]] != ALVO, 'o explorador pisou no alvo'
        sucesso = grid[destino[0]][destino[1]] != PAREDE
        if sucesso:
            real = destino
        explorador.movimento_feito(direcao, sucesso)


def test_mapa_para_grid():
    mapa = {(-1, 0): PAREDE, (0, 0): 'f', (0, 1): ALVO}
    grid, origem = mapa_para_grid(mapa)
    assert origem == (-1, 0)
    assert grid == [[PAREDE, PAREDE], ['f', ALVO]]


@pytest.mark.parametrize('arquivo', sorted(PASTA_MAPAS.glob('*.csv')), ids=lambda p: p.name)
def test_exploracao_reproduz_rota_da_parte1(arquivo):
    grid = carregar_mapa(arquivo)
    inicio_real, alvo_real = encontrar(grid, 'r'), encontrar(grid, 't')
    explorador, posicao_final = explorar_offline(grid)

    # A DFS termina de volta no ponto de partida, tendo achado o alvo.
    assert posicao_final == inicio_real and explorador.pos == explorador.inicio
    assert somar(explorador.alvo, inicio_real) == alvo_real

    # Tudo que o robo anotou bate com o mapa real.
    for (linha, coluna), celula in explorador.mapa.items():
        real = grid[linha + inicio_real[0]][coluna + inicio_real[1]]
        assert (celula == PAREDE) == (real == PAREDE)

    # A rota no mapa construido tem o mesmo tamanho da rota no mapa oficial.
    meu_grid, origem = mapa_para_grid(explorador.mapa)
    for algoritmo in ALGORITMOS.values():
        caminho_oficial, _ = algoritmo(grid, inicio_real, alvo_real)
        meu_caminho, _ = algoritmo(
            meu_grid,
            somar(explorador.inicio, (-origem[0], -origem[1])),
            somar(explorador.alvo, (-origem[0], -origem[1])))
        assert len(meu_caminho) == len(caminho_oficial)
