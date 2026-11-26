"""Exploracao do labirinto com DFS e o mapa que o robo vai construindo.

Como busca.py, este arquivo nao usa ROS: recebe leituras dos sensores, decide
o proximo movimento e guarda o mapa. O no da Parte 2 so faz a ponte com o
simulador, e os testes conseguem simular a exploracao sem abrir o jogo.

Coordenadas relativas: o robo nao sabe onde esta no labirinto, so quanto ja
andou. Por isso a posicao inicial e (0, 0) e cada passo bem-sucedido soma a
direcao a posicao, como a odometria de um robo real.
"""

from .busca import DIRECOES, PAREDE, caminho_para_direcoes

LIVRE = 'f'
ALVO = 't'

# Onde fica cada campo de RobotSensors em relacao ao robo, em (linha, coluna).
SENSORES = {
    'up': (-1, 0),
    'down': (1, 0),
    'left': (0, -1),
    'right': (0, 1),
    'up_left': (-1, -1),
    'up_right': (-1, 1),
    'down_left': (1, -1),
    'down_right': (1, 1),
}


def somar(pos, delta):
    return (pos[0] + delta[0], pos[1] + delta[1])


class Explorador:
    """Explora o labirinto em profundidade (DFS), com volta fisica nos becos.

    A cada passo:
      1. anotar(leitura): grava no mapa o que os 8 sensores veem (so quando
         precisa_ler(), ou seja, na primeira vez em cada celula);
      2. proxima_direcao(): vai para um vizinho livre ainda nao visitado; se
         nao houver, volta uma celula pelo caminho de ida (a pilha);
      3. movimento_feito(direcao, sucesso): atualiza a posicao e a pilha.
    Quando a pilha volta a ter so o inicio, tudo que e alcancavel foi visitado
    e o robo esta de volta ao ponto de partida.
    """

    def __init__(self):
        self.inicio = (0, 0)
        self.pos = self.inicio
        self.mapa = {self.inicio: LIVRE}  # (linha, coluna) -> PAREDE, LIVRE ou ALVO
        self.alvo = None
        self.visitadas = {self.inicio}
        self.pilha = [self.inicio]         # caminho do inicio ate a posicao atual
        self.anotadas = set()              # posicoes onde os sensores ja foram lidos
        self.passos = 0

    def precisa_ler(self):
        """Na volta de um beco o robo ja leu os sensores ali; nao precisa ler de novo."""
        return self.pos not in self.anotadas

    def anotar(self, leitura):
        """leitura: dicionario {'up': 'b', 'right': 'f', ...} vindo do topico de sensores."""
        self.anotadas.add(self.pos)
        for nome, delta in SENSORES.items():
            pos = somar(self.pos, delta)
            celula = leitura[nome]
            if celula == ALVO:
                self.alvo = pos
                self.mapa[pos] = ALVO
            elif celula == PAREDE:
                self.mapa[pos] = PAREDE
            else:
                self.mapa[pos] = LIVRE

    def proxima_direcao(self):
        """Direcao do proximo passo, ou None quando a exploracao terminou."""
        for direcao, delta in DIRECOES.items():
            vizinho = somar(self.pos, delta)
            # So entra em celula LIVRE: o alvo fica anotado mas nao e pisado,
            # porque ao chegar nele o jogo acaba e recusa os proximos passos.
            if self.mapa.get(vizinho) == LIVRE and vizinho not in self.visitadas:
                return direcao
        if len(self.pilha) > 1:
            return caminho_para_direcoes([self.pos, self.pilha[-2]])[0]  # beco: volta
        return None

    def movimento_feito(self, direcao, sucesso):
        destino = somar(self.pos, DIRECOES[direcao])
        if not sucesso:
            self.mapa[destino] = PAREDE  # nao deveria acontecer, mas o mapa fica coerente
            return
        self.passos += 1
        if len(self.pilha) > 1 and destino == self.pilha[-2]:
            self.pilha.pop()
        else:
            self.pilha.append(destino)
            self.visitadas.add(destino)
        self.pos = destino


def mapa_para_grid(mapa):
    """Converte o mapa (dicionario) numa matriz para usar as buscas de busca.py.

    Celulas desconhecidas viram parede: o planejamento so usa o que o robo viu.
    Retorna (grid, origem), em que origem e a coordenada relativa que virou
    grid[0][0]. Para converter: grid[l][c] e a posicao (l + origem[0], c + origem[1]).
    """
    linhas = [pos[0] for pos in mapa]
    colunas = [pos[1] for pos in mapa]
    origem = (min(linhas), min(colunas))
    altura = max(linhas) - origem[0] + 1
    largura = max(colunas) - origem[1] + 1
    grid = [[PAREDE] * largura for _ in range(altura)]
    for (linha, coluna), celula in mapa.items():
        if celula != PAREDE:
            grid[linha - origem[0]][coluna - origem[1]] = celula
    return grid, origem


def desenhar(mapa, inicio=None, alvo=None, rota=()):
    """Desenho em texto: '#' parede, '.' livre, ' ' desconhecido, 'S' inicio, 'T' alvo, '*' rota."""
    rota = set(rota)
    linhas = [pos[0] for pos in mapa]
    colunas = [pos[1] for pos in mapa]
    simbolo = {PAREDE: '#', LIVRE: '.', ALVO: 'T'}
    desenho = []
    for linha in range(min(linhas), max(linhas) + 1):
        texto = ''
        for coluna in range(min(colunas), max(colunas) + 1):
            pos = (linha, coluna)
            if pos == inicio:
                texto += 'S'
            elif pos == alvo:
                texto += 'T'
            elif pos in rota:
                texto += '*'
            else:
                texto += simbolo.get(mapa.get(pos), ' ')
        desenho.append(texto)
    return '\n'.join(desenho)
