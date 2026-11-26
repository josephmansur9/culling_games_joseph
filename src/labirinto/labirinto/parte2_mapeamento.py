"""Parte 2: mapeamento do labirinto.

1. Explora o labirinto com DFS usando so os sensores (/culling_games/robot_sensors)
   e os movimentos (/move_command), sem pedir o mapa ao simulador.
2. Monta o proprio mapa e calcula nele a rota ate o alvo (mesma busca da Parte 1).
3. Comprova o resultado: compara com a rota calculada no mapa oficial (/get_map,
   usado so aqui, como gabarito) e executa a rota ate o alvo.

Uso (com o simulador rodando em outro terminal):
    ros2 run labirinto parte2
    ros2 run labirinto parte2 --ros-args -p algoritmo:=astar -p intervalo:=0.0
"""

import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from cg_interfaces.msg import RobotSensors
from cg_interfaces.srv import GetMap, MoveCmd

from .busca import ALGORITMOS, PAREDE, caminho_para_direcoes, encontrar, montar_grid
from .exploracao import SENSORES, Explorador, desenhar, mapa_para_grid, somar


class Parte2Mapeamento(Node):
    def __init__(self):
        super().__init__('parte2_mapeamento')
        self.declare_parameter('algoritmo', 'bfs')     # 'bfs' ou 'astar'
        self.declare_parameter('intervalo', 0.0)       # pausa extra entre passos da exploracao
        self.declare_parameter('verificar', True)      # comparar com o mapa oficial no final
        self.declare_parameter('executar_rota', True)  # andar ate o alvo pela rota encontrada

        self.mover_cli = self.create_client(MoveCmd, '/move_command')
        self.mapa_cli = self.create_client(GetMap, '/get_map')
        for cliente in (self.mover_cli, self.mapa_cli):
            while not cliente.wait_for_service(timeout_sec=1.0):
                self.get_logger().info(
                    f'Esperando o servico {cliente.srv_name}... o simulador esta rodando?')

        # O simulador publica os sensores com QoS "sensor_data"; quem assina usa o mesmo.
        self.leitura = None
        self.publicada_em = 0  # horario (ns) em que a ultima leitura foi publicada
        self.create_subscription(
            RobotSensors, '/culling_games/robot_sensors', self.ao_receber_sensores,
            qos_profile_sensor_data)

    def ao_receber_sensores(self, msg, info):
        # Com dois argumentos, o rclpy tambem entrega dados da mensagem, como
        # o horario em que ela foi publicada.
        self.leitura = {nome: getattr(msg, nome) for nome in SENSORES}
        self.publicada_em = info['source_timestamp']

    def ler_sensores(self, depois_de, timeout=10.0):
        """Primeira leitura publicada depois do instante depois_de (em ns).

        Mensagens podem chegar atrasadas: uma leitura publicada antes do ultimo
        passo ainda mostra a posicao antiga e estragaria o mapa.
        """
        limite = time.monotonic() + timeout
        while self.publicada_em <= depois_de:
            if time.monotonic() > limite:
                raise RuntimeError('Nenhuma leitura dos sensores. O simulador esta rodando?')
            rclpy.spin_once(self, timeout_sec=0.05)
        return self.leitura

    def chamar(self, cliente, pedido):
        futuro = cliente.call_async(pedido)
        rclpy.spin_until_future_complete(self, futuro)
        return futuro.result()

    def mover(self, direcao):
        pedido = MoveCmd.Request()
        pedido.direction = direcao
        return self.chamar(self.mover_cli, pedido)

    def explorar(self):
        """Etapa 1: DFS ate nao sobrar nada alcancavel por visitar."""
        intervalo = self.get_parameter('intervalo').value
        explorador = Explorador()
        ultimo_movimento = time.time_ns()
        while True:
            if explorador.precisa_ler():
                explorador.anotar(self.ler_sensores(depois_de=ultimo_movimento))
            direcao = explorador.proxima_direcao()
            if direcao is None:
                return explorador
            resposta = self.mover(direcao)
            ultimo_movimento = time.time_ns()  # o jogo ja processou o passo
            if not resposta.success:
                self.get_logger().warn(f'Movimento {direcao} recusado em {explorador.pos}.')
            explorador.movimento_feito(direcao, resposta.success)
            if explorador.passos % 100 == 0 and resposta.success:
                self.get_logger().info(
                    f'Explorando... {explorador.passos} passos, {len(explorador.visitadas)} celulas visitadas')
            if intervalo > 0:
                time.sleep(intervalo)

    def executar(self):
        log = self.get_logger()
        algoritmo = self.get_parameter('algoritmo').value
        if algoritmo not in ALGORITMOS:
            log.error(f"Algoritmo '{algoritmo}' desconhecido. Use: {', '.join(ALGORITMOS)}")
            return False

        # 1. Explorar
        t0 = time.monotonic()
        explorador = self.explorar()
        log.info(f'Exploracao terminada em {time.monotonic() - t0:.1f} s: {explorador.passos} passos, '
                 f'{len(explorador.visitadas)} celulas visitadas, {len(explorador.mapa)} celulas no mapa')
        if explorador.alvo is None:
            log.error('O alvo nao foi encontrado durante a exploracao.')
            return False

        # 2. Planejar no mapa construido (coordenadas relativas -> indices do grid)
        grid, origem = mapa_para_grid(explorador.mapa)
        inicio_grid = somar(explorador.inicio, (-origem[0], -origem[1]))
        alvo_grid = somar(explorador.alvo, (-origem[0], -origem[1]))
        caminho_grid, visitadas = ALGORITMOS[algoritmo](grid, inicio_grid, alvo_grid)
        if caminho_grid is None:
            log.error('Nao ha rota ate o alvo no mapa construido.')
            return False
        direcoes = caminho_para_direcoes(caminho_grid)
        rota = [somar(p, origem) for p in caminho_grid]
        log.info(f'Rota no mapa construido ({algoritmo}): {len(direcoes)} passos, '
                 f'{visitadas} celulas visitadas pela busca\n'
                 + desenhar(explorador.mapa, explorador.inicio, explorador.alvo, rota))

        # 3a. Comparar com o mapa oficial (gabarito). O robo voltou ao inicio no
        # fim da DFS, entao o 'r' do mapa oficial e o ponto de partida.
        if self.get_parameter('verificar').value:
            self.verificar(explorador, algoritmo, direcoes)

        # 3b. Reproduzir a rota no simulador
        if self.get_parameter('executar_rota').value and direcoes:
            for passo, direcao in enumerate(direcoes, start=1):
                resposta = self.mover(direcao)
                if not resposta.success:
                    log.error(f'Passo {passo} ({direcao}) da rota falhou.')
                    return False
                time.sleep(0.05)
            if tuple(resposta.robot_pos) == tuple(resposta.target_pos):
                log.info(f'Alvo alcancado pela rota do mapa construido, em {len(direcoes)} passos!')
            else:
                log.error('A rota terminou fora do alvo.')
                return False
        return True

    def verificar(self, explorador, algoritmo, direcoes):
        log = self.get_logger()
        resposta = self.chamar(self.mapa_cli, GetMap.Request())
        oficial = montar_grid(resposta.occupancy_grid_flattened, resposta.occupancy_grid_shape)
        inicio_real = encontrar(oficial, 'r')
        alvo_real = encontrar(oficial, 't')
        deslocamento = somar(inicio_real, (-explorador.inicio[0], -explorador.inicio[1]))

        # Cada celula anotada pelo robo bate com o mapa oficial?
        erros = 0
        for pos, celula in explorador.mapa.items():
            linha, coluna = somar(pos, deslocamento)
            if (celula == PAREDE) != (oficial[linha][coluna] == PAREDE):
                erros += 1
        livres_oficiais = sum(c != PAREDE for linha in oficial for c in linha)
        livres_mapa = sum(c != PAREDE for c in explorador.mapa.values())
        log.info(f'Mapa construido: {erros} celulas erradas; '
                 f'{livres_mapa} de {livres_oficiais} celulas livres do labirinto conhecidas')

        caminho_oficial, _ = ALGORITMOS[algoritmo](oficial, inicio_real, alvo_real)
        direcoes_oficiais = caminho_para_direcoes(caminho_oficial)
        if direcoes == direcoes_oficiais:
            resultado = 'rotas IDENTICAS'
        elif len(direcoes) == len(direcoes_oficiais):
            resultado = 'mesmo tamanho (ha mais de um caminho minimo)'
        else:
            resultado = 'DIFERENTES: o mapa construido nao reproduz a rota otima'
        log.info(f'Parte 1 (mapa oficial): {len(direcoes_oficiais)} passos | '
                 f'Parte 2 (mapa construido): {len(direcoes)} passos -> {resultado}')


def main(args=None):
    rclpy.init(args=args)
    no = Parte2Mapeamento()
    try:
        no.executar()
    except KeyboardInterrupt:
        pass
    finally:
        no.destroy_node()
        rclpy.try_shutdown()
