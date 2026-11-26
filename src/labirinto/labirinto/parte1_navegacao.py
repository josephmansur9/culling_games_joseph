"""Parte 1: navegacao com mapa.

1. Pede o labirinto inteiro ao simulador (servico /get_map).
2. Calcula a rota mais curta do robo ('r') ate o alvo ('t') com BFS ou A*.
3. Manda a rota, um passo por vez, pelo servico /move_command.

Uso (com o simulador rodando em outro terminal):
    ros2 run labirinto parte1
    ros2 run labirinto parte1 --ros-args -p algoritmo:=astar -p intervalo:=0.05
"""

import time

import rclpy
from rclpy.node import Node
from cg_interfaces.srv import GetMap, MoveCmd

from .busca import ALGORITMOS, caminho_para_direcoes, encontrar, montar_grid


class Parte1Navegacao(Node):
    def __init__(self):
        super().__init__('parte1_navegacao')
        # Parametros ROS: da para mudar na linha de comando com -p nome:=valor.
        self.declare_parameter('algoritmo', 'bfs')  # 'bfs' ou 'astar'
        self.declare_parameter('intervalo', 0.1)    # segundos entre passos, para ver o robo andar

        # Clientes de servico: o simulador e o servidor, este no e o cliente.
        self.mapa_cli = self.create_client(GetMap, '/get_map')
        self.mover_cli = self.create_client(MoveCmd, '/move_command')
        for cliente in (self.mapa_cli, self.mover_cli):
            while not cliente.wait_for_service(timeout_sec=1.0):
                self.get_logger().info(
                    f'Esperando o servico {cliente.srv_name}... o simulador esta rodando?')

    def chamar(self, cliente, pedido):
        """Faz uma chamada de servico e espera a resposta."""
        futuro = cliente.call_async(pedido)
        rclpy.spin_until_future_complete(self, futuro)
        return futuro.result()

    def pedir_mapa(self):
        resposta = self.chamar(self.mapa_cli, GetMap.Request())
        return montar_grid(resposta.occupancy_grid_flattened, resposta.occupancy_grid_shape)

    def mover(self, direcao):
        pedido = MoveCmd.Request()
        pedido.direction = direcao
        return self.chamar(self.mover_cli, pedido)

    def executar(self):
        log = self.get_logger()
        algoritmo = self.get_parameter('algoritmo').value
        intervalo = self.get_parameter('intervalo').value
        if algoritmo not in ALGORITMOS:
            log.error(f"Algoritmo '{algoritmo}' desconhecido. Use: {', '.join(ALGORITMOS)}")
            return False

        # 1. Mapa
        grid = self.pedir_mapa()
        inicio = encontrar(grid, 'r')
        alvo = encontrar(grid, 't')
        log.info(f'Mapa {len(grid)}x{len(grid[0])}: robo em {inicio}, alvo em {alvo}')
        if inicio is None or alvo is None:
            log.error('Robo ou alvo nao estao no mapa. O jogo ja foi vencido? '
                      'Reinicie com: ros2 service call /reset cg_interfaces/srv/Reset "{is_random: false}"')
            return False

        # 2. Rota
        t0 = time.perf_counter()
        caminho, visitadas = ALGORITMOS[algoritmo](grid, inicio, alvo)
        tempo_ms = (time.perf_counter() - t0) * 1000
        if caminho is None:
            log.error('Nao existe caminho ate o alvo.')
            return False
        direcoes = caminho_para_direcoes(caminho)
        log.info(f'{algoritmo}: rota de {len(direcoes)} passos, '
                 f'{visitadas} celulas visitadas, {tempo_ms:.2f} ms')
        log.info('Rota: ' + ''.join(d[0].upper() for d in direcoes) + '  (U=cima D=baixo L=esq R=dir)')
        if not direcoes:
            log.info('O robo ja esta no alvo.')
            return True

        # 3. Execucao
        for passo, direcao in enumerate(direcoes, start=1):
            resposta = self.mover(direcao)
            if not resposta.success:
                posicao = tuple(int(v) for v in resposta.robot_pos)
                log.error(f'Passo {passo} ({direcao}) falhou: parede ou jogo ja vencido. Robo em {posicao}')
                return False
            time.sleep(intervalo)

        final = tuple(int(v) for v in resposta.robot_pos)
        if final == alvo:
            log.info(f'Alvo alcancado em {len(direcoes)} passos!')
            return True
        log.error(f'Rota terminou em {final}, mas o alvo esta em {alvo}.')
        return False


def main(args=None):
    rclpy.init(args=args)
    no = Parte1Navegacao()
    try:
        no.executar()
    except KeyboardInterrupt:
        pass
    finally:
        no.destroy_node()
        rclpy.try_shutdown()
