"""Testes dos algoritmos de busca (rodam sem o simulador).

    cd ~/culling_games && python -m pytest src/labirinto/test -v
"""

import csv
from pathlib import Path

import pytest

from labirinto.busca import (
    ALGORITMOS, DIRECOES, PAREDE, caminho_para_direcoes, encontrar, montar_grid,
)

PASTA_MAPAS = Path(__file__).resolve().parents[2] / 'cg' / 'maps'

LABIRINTO_PEQUENO = [
    list('bbbbbbb'),
    list('brfffbb'),
    list('bbbbfbb'),
    list('bffffbb'),
    list('bfbbbbb'),
    list('bffftbb'),
    list('bbbbbbb'),
]


def carregar_mapa(caminho):
    with open(caminho) as arquivo:
        return [linha for linha in csv.reader(arquivo) if linha]


def test_montar_grid_volta_a_matriz_original():
    achatado = [celula for linha in LABIRINTO_PEQUENO for celula in linha]
    assert montar_grid(achatado, (7, 7)) == LABIRINTO_PEQUENO


@pytest.mark.parametrize('nome', ALGORITMOS)
def test_rota_mais_curta_no_labirinto_pequeno(nome):
    caminho, _ = ALGORITMOS[nome](LABIRINTO_PEQUENO, (1, 1), (5, 4))
    assert caminho[0] == (1, 1) and caminho[-1] == (5, 4)
    assert len(caminho) - 1 == 13


@pytest.mark.parametrize('nome', ALGORITMOS)
def test_sem_saida_retorna_none(nome):
    fechado = [linha[:] for linha in LABIRINTO_PEQUENO]
    fechado[2][4] = PAREDE
    caminho, _ = ALGORITMOS[nome](fechado, (1, 1), (5, 4))
    assert caminho is None


def test_caminho_para_direcoes():
    assert caminho_para_direcoes([(1, 1), (1, 2), (2, 2), (2, 1), (1, 1)]) == \
        ['right', 'down', 'left', 'up']


@pytest.mark.parametrize('arquivo', sorted(PASTA_MAPAS.glob('*.csv')), ids=lambda p: p.name)
def test_mapas_do_simulador(arquivo):
    """Em todos os mapas do jogo: BFS e A* acham rotas validas do mesmo tamanho."""
    grid = carregar_mapa(arquivo)
    inicio, alvo = encontrar(grid, 'r'), encontrar(grid, 't')
    tamanhos = {}
    for nome, algoritmo in ALGORITMOS.items():
        caminho, _ = algoritmo(grid, inicio, alvo)
        assert caminho is not None, f'{nome} nao achou rota'
        # Simula os passos: nenhum pode entrar em parede, e o ultimo para no alvo.
        pos = inicio
        for direcao in caminho_para_direcoes(caminho):
            pos = (pos[0] + DIRECOES[direcao][0], pos[1] + DIRECOES[direcao][1])
            assert grid[pos[0]][pos[1]] != PAREDE
        assert pos == alvo
        tamanhos[nome] = len(caminho) - 1
    assert len(set(tamanhos.values())) == 1, tamanhos
