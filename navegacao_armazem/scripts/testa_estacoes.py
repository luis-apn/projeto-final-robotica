#!/usr/bin/env python3
"""Teste automático da navegação: visita as estações da prova e mede tudo.

Projeto final, Frente 2. Usa o nav2_simple_commander para mandar o robô, em
sequência, para cada estação lida de /challenge04/mission, e mede, para cada
trecho:
  - resultado do Nav2 (SUCCEEDED, FAILED, CANCELED ou TEMPO_ESGOTADO);
  - tempo (relógio de parede, como o avaliador conta, e tempo simulado);
  - erro final: distância entre a pose REAL do robô (/ground_truth) e a estação;
  - erro da localização no fim do trecho (TF map → base_link contra a pose real);
  - número de recoveries do Nav2 (feedback da ação);
  - maior travamento: maior tempo sem sair de um círculo de raio_travamento;
  - colisões com os obstáculos móveis: sobreposição entre o corpo do robô e a
    forma exata de cada obstáculo (poses em /gazebo/model_states, tamanhos em
    dynamic_obstacles.json);
  - folga mínima medida pelo LiDAR (distância do ponto mais próximo do /scan
    ao corpo do robô) e contatos (folga abaixo de folga_contato em 2 scans
    seguidos). Pega batidas em prateleiras e paredes.

O /ground_truth e o /gazebo/model_states servem SÓ para medir. A navegação
recebe apenas as coordenadas das estações (frame map) e se vira com o LiDAR.

Uso (com arena, robô, localização e navegação já rodando):
  ros2 run navegacao_armazem testa_estacoes.py
  ros2 run navegacao_armazem testa_estacoes.py --ros-args -p rodadas:=3 \\
      -p rotulo:="v=0.5 infl=0.45" -p csv:=/tmp/teste.csv

Com a localização da Frente 1 (AMCL), passe -p localizador:=amcl.

Parâmetros:
  ordem             estações em sequência (o robô começa em HOME)
  rodadas           quantas vezes repetir a sequência (3)
  iniciar_prova     chama /challenge04/start para os obstáculos andarem (true)
  localizador       nó que o waitUntilNav2Active espera: controller_server no
                    modo SLAM, amcl com o localizacao.launch.py
  tempo_max_trecho  s de parede; depois disso o objetivo é cancelado (180)
  limite_erro       m; chegada boa = SUCCEEDED e erro real menor que isso (0,4)
  limite_travamento s; travamento maior que isso reprova a rodada (20)
  raio_travamento   m; parado = sem sair de um círculo deste raio (0,10)
  folga_contato     m; folga do LiDAR abaixo disso conta como contato (0,02)
  rotulo            texto livre para identificar a configuração testada (sem
                    ":" no texto, que o --ros-args lê como YAML)
  csv               caminho de um CSV com uma linha por trecho (vazio = não grava)
"""
import csv
import json
import math
import os
import threading
import time

import numpy as np
import rclpy
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

# Sequência sugerida no planejamento (seção 9): passa por todas as estações e
# cruza as rotas dos três obstáculos móveis. O robô sai de HOME.
ORDEM_PADRAO = 'RACK_A,AUDIT,RACK_B,PACK_A,RACK_C,PACK_B,RACK_D,HOME'

# Corpo real do my_robot no frame base_link (URDF do robo_armazem), sem folga:
# chassi de x -0,30 a +0,10 m, rodas até y ±0,155 m.
CORPO_XMIN, CORPO_XMAX = -0.30, 0.10
CORPO_YMIN, CORPO_YMAX = -0.155, 0.155

# Abaixo disso (m) o corpo do robô e um obstáculo móvel estão encostados
LIMIAR_COLISAO_MOVEL = 0.01


# ----------------------------------------------------------------------------
# Geometria 2D
# ----------------------------------------------------------------------------
def yaw_do_quaternio(q):
    """Ângulo em torno de z de um quatérnio (x, y, z, w)."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def retangulo(x, y, yaw, xmin, xmax, ymin, ymax):
    """Cantos (4x2) de um retângulo dado no frame local e posto na pose (x, y, yaw)."""
    local = np.array([[xmin, ymin], [xmax, ymin], [xmax, ymax], [xmin, ymax]])
    c, s = math.cos(yaw), math.sin(yaw)
    rot = np.array([[c, -s], [s, c]])
    return local @ rot.T + np.array([x, y])


def _projecoes_separam(p, q):
    """Teorema do eixo separador: True se algum eixo das arestas de p separa p e q."""
    for i in range(len(p)):
        aresta = p[(i + 1) % len(p)] - p[i]
        normal = np.array([-aresta[1], aresta[0]])
        pp, pq = p @ normal, q @ normal
        if pp.max() < pq.min() or pq.max() < pp.min():
            return True
    return False


def _dist_ponto_segmento(pt, a, b):
    ab = b - a
    t = np.clip(np.dot(pt - a, ab) / max(np.dot(ab, ab), 1e-12), 0.0, 1.0)
    return float(np.linalg.norm(pt - (a + t * ab)))


def dist_poligonos(p, q):
    """Distância entre dois polígonos convexos (0 se se tocam ou se cruzam)."""
    if not _projecoes_separam(p, q) and not _projecoes_separam(q, p):
        return 0.0
    d = float('inf')
    for poli_a, poli_b in ((p, q), (q, p)):
        for pt in poli_a:
            for i in range(len(poli_b)):
                d = min(d, _dist_ponto_segmento(pt, poli_b[i], poli_b[(i + 1) % len(poli_b)]))
    return d


def dist_pontos_corpo(px, py):
    """Distância de pontos (no frame base_link) ao retângulo do corpo do robô."""
    dx = np.maximum(np.maximum(CORPO_XMIN - px, 0.0), px - CORPO_XMAX)
    dy = np.maximum(np.maximum(CORPO_YMIN - py, 0.0), py - CORPO_YMAX)
    return np.hypot(dx, dy)


# ----------------------------------------------------------------------------
# Nó de medição (roda numa thread própria)
# ----------------------------------------------------------------------------
class Medidor(Node):
    """Assina a missão, a pose real, os modelos do Gazebo e o scan; mede cada trecho."""

    def __init__(self):
        super().__init__('testa_estacoes',
                         parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.p = {
            'ordem': self.declare_parameter('ordem', ORDEM_PADRAO).value,
            'rodadas': int(self.declare_parameter('rodadas', 3).value),
            'iniciar_prova': bool(self.declare_parameter('iniciar_prova', True).value),
            'localizador': self.declare_parameter('localizador', 'controller_server').value,
            'tempo_max_trecho': float(self.declare_parameter('tempo_max_trecho', 180.0).value),
            'limite_erro': float(self.declare_parameter('limite_erro', 0.4).value),
            'limite_travamento': float(self.declare_parameter('limite_travamento', 20.0).value),
            'raio_travamento': float(self.declare_parameter('raio_travamento', 0.10).value),
            'folga_contato': float(self.declare_parameter('folga_contato', 0.02).value),
            'nome_robo': self.declare_parameter('nome_robo', 'my_robot').value,
            'arquivo_obstaculos': self.declare_parameter('arquivo_obstaculos', '').value,
            'rotulo': self.declare_parameter('rotulo', '').value,
            'csv': self.declare_parameter('csv', '').value,
        }

        self.lock = threading.Lock()
        self.estacoes = {}          # nome → (x, y), lido da missão
        self.versao_missao = None
        self.cenario = None
        self.real = None            # (x, y, yaw) do /ground_truth
        self.obstaculos = self._carregar_obstaculos()
        self._zerar_trecho()

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        latched = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                             reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/challenge04/mission', self.missao_cb, latched)
        self.create_subscription(Odometry, '/ground_truth', self.real_cb, 10)
        self.create_subscription(ModelStates, '/gazebo/model_states', self.modelos_cb, 10)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, qos_profile_sensor_data)
        self.pub_marcadores = self.create_publisher(MarkerArray, '/testa_estacoes/estacoes', latched)
        self.cli_start = self.create_client(Trigger, '/challenge04/start')

    # ------------------------------------------------------------------
    def _carregar_obstaculos(self):
        """Formas dos obstáculos móveis (só para medir colisão)."""
        caminho = self.p['arquivo_obstaculos']
        if not caminho:
            try:
                share = get_package_share_directory('warehouse_task_challenge')
                caminho = os.path.join(share, 'config', 'dynamic_obstacles.json')
            except PackageNotFoundError:
                caminho = ''
        if not caminho or not os.path.isfile(caminho):
            self.get_logger().warn('dynamic_obstacles.json não encontrado: '
                                   'colisões com obstáculos móveis NÃO serão medidas.')
            return {}
        with open(caminho, 'r', encoding='utf-8') as f:
            dados = json.load(f)
        formas = {}
        for e in dados.get('entities', []):
            if e.get('shape') == 'cylinder':
                formas[e['name']] = ('cilindro', float(e['radius']))
            else:
                formas[e['name']] = ('caixa', float(e['size'][0]), float(e['size'][1]))
        self.get_logger().info('Medindo colisões com %d obstáculos móveis (%s)' % (
            len(formas), ', '.join(sorted(formas))))
        return formas

    def _zerar_trecho(self):
        self.t_parede0 = time.monotonic()
        self.t_sim0 = None
        self.dist_percorrida = 0.0
        self.ultimo_xy = None
        self.ancora_xy = None
        self.ancora_t = time.monotonic()
        self.max_parado = 0.0
        self.colisoes_moveis = 0
        self.em_contato_movel = set()
        self.dist_min_moveis = float('inf')
        self.folga_min_scan = float('inf')
        self.contatos_scan = 0
        self.scans_perto = 0
        self.em_contato_scan = False

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------
    def missao_cb(self, msg):
        try:
            missao = json.loads(msg.data)
        except ValueError:
            self.get_logger().error('Missão com JSON inválido')
            return
        estacoes = {nome: (float(d['x']), float(d['y']))
                    for nome, d in missao.get('stations', {}).items()}
        with self.lock:
            self.estacoes = estacoes
            self.versao_missao = missao.get('version')
            self.cenario = missao.get('scenario')
        self.publicar_marcadores(estacoes)

    def real_cb(self, msg):
        p = msg.pose.pose
        x, y, yaw = p.position.x, p.position.y, yaw_do_quaternio(p.orientation)
        agora = time.monotonic()
        with self.lock:
            self.real = (x, y, yaw)
            if self.ultimo_xy is not None:
                self.dist_percorrida += math.hypot(x - self.ultimo_xy[0], y - self.ultimo_xy[1])
            self.ultimo_xy = (x, y)
            # Travamento: tempo desde a última vez que o robô saiu do círculo
            if (self.ancora_xy is None or
                    math.hypot(x - self.ancora_xy[0], y - self.ancora_xy[1]) > self.p['raio_travamento']):
                self.ancora_xy = (x, y)
                self.ancora_t = agora
            self.max_parado = max(self.max_parado, agora - self.ancora_t)

    def modelos_cb(self, msg):
        if not self.obstaculos:
            return
        try:
            i = msg.name.index(self.p['nome_robo'])
        except ValueError:
            return
        pr = msg.pose[i]
        rx, ry, ryaw = pr.position.x, pr.position.y, yaw_do_quaternio(pr.orientation)
        corpo = retangulo(rx, ry, ryaw, CORPO_XMIN, CORPO_XMAX, CORPO_YMIN, CORPO_YMAX)

        distancias = {}
        for nome, forma in self.obstaculos.items():
            try:
                j = msg.name.index(nome)
            except ValueError:
                continue
            po = msg.pose[j]
            ox, oy = po.position.x, po.position.y
            if forma[0] == 'cilindro':
                # Centro do cilindro no frame do robô → distância ao retângulo − raio
                c, s = math.cos(ryaw), math.sin(ryaw)
                lx = c * (ox - rx) + s * (oy - ry)
                ly = -s * (ox - rx) + c * (oy - ry)
                d = float(dist_pontos_corpo(np.array(lx), np.array(ly))) - forma[1]
            else:
                oyaw = yaw_do_quaternio(po.orientation)
                cx, cy = forma[1] / 2.0, forma[2] / 2.0
                d = dist_poligonos(corpo, retangulo(ox, oy, oyaw, -cx, cx, -cy, cy))
            distancias[nome] = d

        with self.lock:
            for nome, d in distancias.items():
                self.dist_min_moveis = min(self.dist_min_moveis, max(d, 0.0))
                if d < LIMIAR_COLISAO_MOVEL:
                    if nome not in self.em_contato_movel:
                        self.em_contato_movel.add(nome)
                        self.colisoes_moveis += 1
                        self.get_logger().error('COLISÃO com %s (robô em %.2f, %.2f)' % (nome, rx, ry))
                else:
                    self.em_contato_movel.discard(nome)

    def scan_cb(self, msg):
        r = np.asarray(msg.ranges, dtype=float)
        ang = msg.angle_min + msg.angle_increment * np.arange(len(r))
        ok = np.isfinite(r) & (r >= msg.range_min) & (r <= msg.range_max)
        if not ok.any():
            return
        # lidar_link fica sobre o base_link (x = y = 0, sem rotação)
        folga = float(dist_pontos_corpo(r[ok] * np.cos(ang[ok]), r[ok] * np.sin(ang[ok])).min())
        with self.lock:
            self.folga_min_scan = min(self.folga_min_scan, folga)
            if folga <= self.p['folga_contato']:
                self.scans_perto += 1
                if self.scans_perto >= 2 and not self.em_contato_scan:
                    self.em_contato_scan = True
                    self.contatos_scan += 1
                    self.get_logger().error('CONTATO pelo LiDAR: folga %.3f m' % folga)
            else:
                self.scans_perto = 0
                self.em_contato_scan = False

    # ------------------------------------------------------------------
    # Trechos
    # ------------------------------------------------------------------
    def abrir_trecho(self):
        """Começa um trecho: zera os acumuladores de tempo, distância e travamento.

        Colisões e folga NÃO são zeradas aqui (e sim no fechar_trecho), para
        que nada que aconteça entre dois trechos se perca.
        """
        with self.lock:
            self.t_parede0 = time.monotonic()
            self.t_sim0 = self.get_clock().now()
            self.dist_percorrida = 0.0
            self.ancora_xy = None
            self.ancora_t = time.monotonic()
            self.max_parado = 0.0

    def fechar_trecho(self, alvo_x, alvo_y):
        """Fotografa as medidas do trecho e zera os acumuladores."""
        erro_loc = None
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', Time())
            est = (tf.transform.translation.x, tf.transform.translation.y)
        except TransformException:
            est = None
        with self.lock:
            agora_sim = self.get_clock().now()
            real = self.real
            dados = {
                'tempo_s': time.monotonic() - self.t_parede0,
                'tempo_sim_s': ((agora_sim - self.t_sim0).nanoseconds * 1e-9
                                if self.t_sim0 is not None else float('nan')),
                'erro_m': (math.hypot(real[0] - alvo_x, real[1] - alvo_y)
                           if real else float('nan')),
                'dist_m': self.dist_percorrida,
                'max_parado_s': self.max_parado,
                'colisoes_moveis': self.colisoes_moveis,
                'dist_min_moveis_m': self.dist_min_moveis,
                'folga_min_scan_m': self.folga_min_scan,
                'contatos_scan': self.contatos_scan,
            }
            if est is not None and real is not None:
                erro_loc = math.hypot(est[0] - real[0], est[1] - real[1])
            dados['erro_loc_m'] = erro_loc if erro_loc is not None else float('nan')
            # Zera colisões e folga para o próximo trecho
            self.colisoes_moveis = 0
            self.dist_min_moveis = float('inf')
            self.folga_min_scan = float('inf')
            self.contatos_scan = 0
        return dados

    # ------------------------------------------------------------------
    def publicar_marcadores(self, estacoes):
        """Estações no frame map para o RViz (rviz/navegacao.rviz)."""
        arr = MarkerArray()
        for i, (nome, (x, y)) in enumerate(sorted(estacoes.items())):
            disco = Marker()
            disco.header.frame_id = 'map'
            disco.ns, disco.id = 'estacoes', i
            disco.type, disco.action = Marker.CYLINDER, Marker.ADD
            disco.pose.position.x, disco.pose.position.y, disco.pose.position.z = x, y, 0.01
            disco.pose.orientation.w = 1.0
            # Diâmetro = 2 × limite de erro do teste (0,4 m)
            disco.scale.x = disco.scale.y = 2.0 * self.p['limite_erro']
            disco.scale.z = 0.02
            disco.color.r, disco.color.g, disco.color.b, disco.color.a = 0.1, 0.6, 1.0, 0.5
            texto = Marker()
            texto.header.frame_id = 'map'
            texto.ns, texto.id = 'nomes', i
            texto.type, texto.action = Marker.TEXT_VIEW_FACING, Marker.ADD
            texto.pose.position.x, texto.pose.position.y, texto.pose.position.z = x, y, 0.5
            texto.pose.orientation.w = 1.0
            texto.scale.z = 0.3
            texto.color.r = texto.color.g = texto.color.b = texto.color.a = 1.0
            texto.text = nome
            arr.markers += [disco, texto]
        self.pub_marcadores.publish(arr)


# ----------------------------------------------------------------------------
# Teste
# ----------------------------------------------------------------------------
def esperar(condicao, timeout, intervalo=0.2):
    limite = time.monotonic() + timeout
    while time.monotonic() < limite:
        if condicao():
            return True
        time.sleep(intervalo)
    return condicao()


def objetivo(x, y, yaw):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    # stamp zero = "a TF mais recente": o nó do simple commander usa o relógio
    # do sistema, e o Nav2 usa o tempo simulado.
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


def nome_resultado(resultado, tempo_esgotado):
    if tempo_esgotado:
        return 'TEMPO_ESGOTADO'
    return {TaskResult.SUCCEEDED: 'SUCCEEDED', TaskResult.FAILED: 'FAILED',
            TaskResult.CANCELED: 'CANCELED'}.get(resultado, 'UNKNOWN')


def fmt(v, casas=2):
    if v is None or (isinstance(v, float) and (math.isnan(v) or math.isinf(v))):
        return '-'
    return '%.*f' % (casas, v)


def executar_trecho(med, nav, log, rodada, estacao, origem, alvo):
    p = med.p
    yaw = math.atan2(alvo[1] - origem[1], alvo[0] - origem[0])
    med.abrir_trecho()
    t0 = time.monotonic()
    recoveries = 0
    tempo_esgotado = False
    if not nav.goToPose(objetivo(alvo[0], alvo[1], yaw)):
        resultado = TaskResult.FAILED
    else:
        ultimo_log = t0
        while not nav.isTaskComplete():
            fb = nav.getFeedback()
            if fb is not None:
                recoveries = max(recoveries, fb.number_of_recoveries)
            agora = time.monotonic()
            if not tempo_esgotado and agora - t0 > p['tempo_max_trecho']:
                log.warn('%s: %.0f s sem chegar, cancelando' % (estacao, agora - t0))
                tempo_esgotado = True
                nav.cancelTask()
            if agora - ultimo_log > 10.0 and fb is not None:
                ultimo_log = agora
                log.info('  ... %s: faltam %.1f m, %.0f s, %d recoveries' % (
                    estacao, fb.distance_remaining, agora - t0, recoveries))
        resultado = nav.getResult()

    d = med.fechar_trecho(alvo[0], alvo[1])
    d.update({
        'rodada': rodada, 'estacao': estacao, 'alvo_x': alvo[0], 'alvo_y': alvo[1],
        'resultado': nome_resultado(resultado, tempo_esgotado), 'recoveries': recoveries,
    })
    d['chegou'] = d['resultado'] == 'SUCCEEDED' and d['erro_m'] < p['limite_erro']
    d['colisoes'] = d['colisoes_moveis'] + d['contatos_scan']
    d['travou'] = d['max_parado_s'] > p['limite_travamento']
    marca = 'OK ' if d['chegou'] and not d['colisoes'] and not d['travou'] else 'XX '
    log.info('%s R%d %-7s %-14s %5.1f s  erro %.2f m  loc %s m  rec %d  parado %4.1f s  '
             'colis %d  folga %s m  dmin_movel %s m' % (
                 marca, rodada, estacao, d['resultado'], d['tempo_s'], d['erro_m'],
                 fmt(d['erro_loc_m']), recoveries, d['max_parado_s'], d['colisoes'],
                 fmt(d['folga_min_scan_m'], 3), fmt(d['dist_min_moveis_m'])))
    return d


def resumo_rodada(trechos, p):
    n = len(trechos)
    chegadas = sum(t['chegou'] for t in trechos)
    colisoes = sum(t['colisoes'] for t in trechos)
    travamento = max((t['max_parado_s'] for t in trechos), default=0.0)
    return {
        'trechos': n,
        'chegadas': chegadas,
        'tempo_s': sum(t['tempo_s'] for t in trechos),
        'dist_m': sum(t['dist_m'] for t in trechos),
        'erro_medio_m': sum(t['erro_m'] for t in trechos) / max(n, 1),
        'erro_max_m': max((t['erro_m'] for t in trechos), default=float('nan')),
        'recoveries': sum(t['recoveries'] for t in trechos),
        'colisoes': colisoes,
        'max_parado_s': travamento,
        'folga_min_m': min((t['folga_min_scan_m'] for t in trechos), default=float('inf')),
        'aprovada': chegadas == n and colisoes == 0 and travamento <= p['limite_travamento'],
    }


def imprimir_resumo(log, rodadas, p):
    linhas = ['', '=' * 78, 'RESUMO testa_estacoes  %s' % (p['rotulo'] or ''), '=' * 78,
              '| Rodada | Chegadas | Tempo (s) | Dist (m) | Erro médio/máx (m) | Recoveries '
              '| Colisões | Maior parada (s) | Folga mín (m) | OK? |',
              '|---|---|---|---|---|---|---|---|---|---|']
    for i, r in enumerate(rodadas, 1):
        linhas.append('| %d | %d/%d | %.0f | %.1f | %.2f / %.2f | %d | %d | %.1f | %s | %s |' % (
            i, r['chegadas'], r['trechos'], r['tempo_s'], r['dist_m'], r['erro_medio_m'],
            r['erro_max_m'], r['recoveries'], r['colisoes'], r['max_parado_s'],
            fmt(r['folga_min_m'], 3), 'sim' if r['aprovada'] else 'NÃO'))
    aprovadas = sum(r['aprovada'] for r in rodadas)
    linhas.append('')
    linhas.append('Critério (seção 9): chegada < %.2f m da pose real, nenhuma colisão, nenhum '
                  'travamento > %.0f s.  Rodadas aprovadas: %d/%d  →  %s' % (
                      p['limite_erro'], p['limite_travamento'], aprovadas, len(rodadas),
                      'PASSOU' if rodadas and aprovadas == len(rodadas) else 'NÃO PASSOU'))
    for linha in linhas:
        log.info(linha)


def gravar_csv(caminho, trechos, p, cenario):
    campos = ['rotulo', 'semente', 'rodada', 'estacao', 'alvo_x', 'alvo_y', 'resultado',
              'chegou', 'tempo_s', 'tempo_sim_s', 'erro_m', 'erro_loc_m', 'dist_m',
              'recoveries', 'max_parado_s', 'colisoes', 'colisoes_moveis', 'contatos_scan',
              'dist_min_moveis_m', 'folga_min_scan_m']
    semente = (cenario or {}).get('seed', '') if isinstance(cenario, dict) else ''
    novo = not os.path.isfile(caminho)
    with open(caminho, 'a', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=campos, extrasaction='ignore')
        if novo:
            w.writeheader()
        for t in trechos:
            linha = dict(t, rotulo=p['rotulo'], semente=semente)
            for k, v in linha.items():
                if isinstance(v, float):
                    linha[k] = round(v, 3)
            w.writerow(linha)


def rodar(med, nav):
    p = med.p
    log = med.get_logger()

    log.info('Esperando /challenge04/mission (QoS transient-local)...')
    if not esperar(lambda: bool(med.estacoes), 60.0):
        log.error('Missão não recebida em 60 s. O arena.launch.py está rodando?')
        return
    ordem = [s.strip() for s in p['ordem'].split(',') if s.strip()]
    faltando = [s for s in ordem if s not in med.estacoes]
    if faltando:
        log.error('Estações fora da missão: %s (existem: %s)' % (faltando, sorted(med.estacoes)))
        return
    log.info('Missão v%s, cenário %s. Estações: %s' % (
        med.versao_missao, json.dumps(med.cenario, ensure_ascii=False),
        ', '.join('%s (%.2f, %.2f)' % (n, *med.estacoes[n]) for n in ordem)))

    if not esperar(lambda: med.real is not None, 30.0):
        log.error('Sem /ground_truth em 30 s. O robo.launch.py está rodando?')
        return

    if p['iniciar_prova']:
        if med.cli_start.wait_for_service(timeout_sec=30.0):
            fut = med.cli_start.call_async(Trigger.Request())
            esperar(fut.done, 10.0)
            r = fut.result() if fut.done() else None
            log.info('/challenge04/start: %s' % (
                '%s, %s' % (r.success, r.message) if r else 'sem resposta'))
        else:
            log.warn('/challenge04/start indisponível: os obstáculos podem estar parados')

    log.info('Esperando o Nav2 ficar ativo (localizer=%s)...' % p['localizador'])
    nav.waitUntilNav2Active(localizer=p['localizador'])

    todas, rodadas = [], []
    for rodada in range(1, p['rodadas'] + 1):
        log.info('---- Rodada %d/%d: %s' % (rodada, p['rodadas'], ' → '.join(['início'] + ordem)))
        with med.lock:
            origem = (med.real[0], med.real[1])
        trechos = []
        for estacao in ordem:
            with med.lock:
                alvo = med.estacoes[estacao]
            trechos.append(executar_trecho(med, nav, log, rodada, estacao, origem, alvo))
            origem = alvo
        todas += trechos
        rodadas.append(resumo_rodada(trechos, p))
        if p['csv']:
            gravar_csv(os.path.expanduser(p['csv']), trechos, p, med.cenario)

    imprimir_resumo(log, rodadas, p)
    if p['csv']:
        log.info('Trechos gravados em %s' % os.path.expanduser(p['csv']))


def main():
    rclpy.init()
    med = Medidor()
    executor = SingleThreadedExecutor()
    executor.add_node(med)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    # O simple commander gira o próprio nó (spin_until_future_complete), então
    # ele fica FORA do executor do medidor.
    nav = BasicNavigator(node_name='testa_estacoes_navegador')
    try:
        rodar(med, nav)
    except (KeyboardInterrupt, ExternalShutdownException):
        try:
            nav.cancelTask()
        except Exception:  # noqa: BLE001 - encerrando de qualquer jeito
            pass
    finally:
        executor.shutdown()
        nav.destroy_node()
        med.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
