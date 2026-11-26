"""Algoritmos de busca em grafo para o labirinto.

Este arquivo nao usa ROS: so recebe uma matriz e devolve uma rota. Assim ele
pode ser testado sozinho e reaproveitado na Parte 2, rodando a mesma busca no
mapa que o robo construiu.

O labirinto e um grafo:
  - cada celula que nao e parede ('b') e um no;
  - cada par de celulas livres vizinhas (cima, baixo, esquerda, direita) e uma
    aresta, com custo 1.
"""

from collections import deque
import heapq

PAREDE = 'b'

# Cada direcao aceita pelo /move_command e quanto ela soma em (linha, coluna).
# A linha cresce para baixo, como numa matriz: 'up' diminui a linha.
DIRECOES = {
    'up': (-1, 0),
    'down': (1, 0),
    'left': (0, -1),
    'right': (0, 1),
}


def montar_grid(celulas, formato):
    """Transforma a lista achatada do /get_map numa matriz grid[linha][coluna].

    O simulador manda as linhas uma depois da outra: com formato (29, 29), os
    29 primeiros elementos sao a linha 0, os 29 seguintes a linha 1, e assim
    por diante.
    """
    linhas, colunas = formato
    return [list(celulas[i * colunas:(i + 1) * colunas]) for i in range(linhas)]


def encontrar(grid, valor):
    """Posicao (linha, coluna) da primeira celula igual a valor, ou None."""
    for i, linha in enumerate(grid):
        for j, celula in enumerate(linha):
            if celula == valor:
                return (i, j)
    return None


def vizinhos(grid, pos):
    """Celulas livres vizinhas de pos: as arestas que saem desse no."""
    linha, coluna = pos
    for d_linha, d_coluna in DIRECOES.values():
        nova_linha, nova_coluna = linha + d_linha, coluna + d_coluna
        dentro = 0 <= nova_linha < len(grid) and 0 <= nova_coluna < len(grid[0])
        if dentro and grid[nova_linha][nova_coluna] != PAREDE:
            yield (nova_linha, nova_coluna)


def reconstruir_caminho(veio_de, alvo):
    """Volta do alvo ate o inicio seguindo veio_de, e inverte a lista."""
    caminho = [alvo]
    while veio_de[caminho[-1]] is not None:
        caminho.append(veio_de[caminho[-1]])
    caminho.reverse()
    return caminho


def bfs(grid, inicio, alvo):
    """Busca em largura (Breadth-First Search).

    Explora o labirinto em "ondas": primeiro todas as celulas a 1 passo do
    inicio, depois todas a 2 passos, e assim por diante. Como todo passo custa
    1, a primeira vez que a onda chega no alvo e pelo caminho mais curto.

    Retorna (caminho, celulas_visitadas). caminho e a lista de posicoes do
    inicio ao alvo, ou None se nao existir rota.
    """
    veio_de = {inicio: None}  # celula -> de onde chegamos nela
    fila = deque([inicio])    # FIFO: quem entra primeiro sai primeiro
    while fila:
        atual = fila.popleft()
        if atual == alvo:
            return reconstruir_caminho(veio_de, alvo), len(veio_de)
        for vizinho in vizinhos(grid, atual):
            if vizinho not in veio_de:
                veio_de[vizinho] = atual
                fila.append(vizinho)
    return None, len(veio_de)


def manhattan(a, b):
    """Distancia em passos entre a e b se nao houvesse paredes."""
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def a_estrela(grid, inicio, alvo):
    """Busca A* (A-estrela).

    Como a BFS, encontra o caminho mais curto, mas escolhe primeiro as celulas
    que parecem mais promissoras: as que tem menor
        f = g (passos ja dados desde o inicio) + h (distancia de Manhattan ate o alvo).
    Como h nunca superestima a distancia real, o caminho continua sendo o mais
    curto, e em geral menos celulas sao visitadas que na BFS.

    Retorna (caminho, celulas_visitadas), igual a bfs().
    """
    veio_de = {inicio: None}
    custo = {inicio: 0}  # celula -> g, o menor numero de passos conhecido ate ela
    fronteira = [(manhattan(inicio, alvo), 0, inicio)]  # heap ordenado por f
    while fronteira:
        _, g, atual = heapq.heappop(fronteira)
        if atual == alvo:
            return reconstruir_caminho(veio_de, alvo), len(custo)
        if g > custo[atual]:
            continue  # entrada velha: ja achamos um caminho melhor ate aqui
        for vizinho in vizinhos(grid, atual):
            novo_g = g + 1
            if novo_g < custo.get(vizinho, float('inf')):
                custo[vizinho] = novo_g
                veio_de[vizinho] = atual
                heapq.heappush(fronteira, (novo_g + manhattan(vizinho, alvo), novo_g, vizinho))
    return None, len(custo)


ALGORITMOS = {
    'bfs': bfs,
    'astar': a_estrela,
}


def caminho_para_direcoes(caminho):
    """Converte [(1, 1), (1, 2), (2, 2)] em ['right', 'down'] para o /move_command."""
    nome_do_passo = {delta: nome for nome, delta in DIRECOES.items()}
    return [
        nome_do_passo[(b[0] - a[0], b[1] - a[1])]
        for a, b in zip(caminho, caminho[1:])
    ]
