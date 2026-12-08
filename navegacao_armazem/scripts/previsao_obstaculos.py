#!/usr/bin/env python3
"""Previsão dos obstáculos móveis a partir do LiDAR (projeto final, Frente 2).

Problema: o costmap do Nav2 só marca onde o obstáculo ESTÁ. Os carrinhos da
prova andam a ~0,35 m/s por faixas fixas e não desviam do robô. Se o robô
entra na faixa, ou para dentro dela, o carrinho bate nele (e o empurrão ainda
estraga a localização).

Solução: detectar o que está se movendo só com o /scan, estimar a velocidade e
publicar a faixa que cada obstáculo vai ocupar nos próximos `horizonte_s`
segundos como custo nos dois costmaps (ver config/nav2_params.yaml). Assim o
planejador e o controlador evitam o caminho do carrinho, e não só o lugar onde
ele está.

Como detecta movimento (sem mapa, funciona com SLAM ou AMCL):
  1. Cada scan vira pontos no frame odom (TF odom → lidar_link no instante do
     scan). Objetos parados ficam parados nesse frame.
  2. Cada ponto atual é comparado com o scan de `janela_s` segundos atrás: se
     o raio antigo naquela direção passava ALÉM do ponto (o lugar estava
     livre) e agora há algo ali, o ponto é de um objeto que se moveu.
  3. Os pontos móveis são agrupados (vizinhos no scan a menos de
     `dist_cluster`) e cada grupo é associado a uma trilha pela proximidade.
  4. A velocidade de cada trilha é a reta (mínimos quadrados) da posição do
     grupo no último segundo. Trilha confirmada = vista em `min_deteccoes`
     scans, por pelo menos 0,4 s, com velocidade entre `vel_min` e `vel_max`.
  5. Previsão: os pontos do grupo deslocados por v·t, t de 0 a `horizonte_s`.

A previsão vira CUSTO GRADUAL (0 a 99 numa OccupancyGrid, nunca letal): alto
perto da faixa prevista e maior para onde o obstáculo chega antes (urgência 1
em t = 0 até `urgencia_final` em t = horizonte). Duas grades:
  - costmap LOCAL (MPPI): /obstaculos_moveis/custo, janela de 8 x 8 m em volta
    do robô no frame odom, lida por uma StaticLayer própria.
  - costmap GLOBAL (NavFn): /mapa_navegacao, o próprio /map com a faixa somada
    por cima (mesma geometria e frame do /map). A static_layer do global lê
    este tópico no lugar do /map. Uma segunda StaticLayer no global não serve:
    ela redimensionaria o costmap a cada grade e apagaria o mapa.
Por que não letal: se a faixa letal cai em cima do robô (o carrinho vindo na
direção dele), todas as trajetórias do MPPI começam "em colisão" e o NavFn não
acha caminho para sair. O Nav2 para o robô e o carrinho bate nele. Com custo
gradual, o caminho mais barato é sair da faixa. Colisão de verdade continua
sendo o obstáculo visto no /scan (obstacle_layer).

O tópico /challenge04/dynamic_obstacles/state (diagnóstico do avaliador) NÃO é
usado: a regra da prova exige que os obstáculos sejam percebidos pelo LiDAR.

Tópicos:
  entrada  /scan                              sensor_msgs/LaserScan
           /map                               nav_msgs/OccupancyGrid (SLAM ou map_server)
  saída    /obstaculos_moveis/previsao        sensor_msgs/PointCloud2 (frame odom)
           /obstaculos_moveis/custo           nav_msgs/OccupancyGrid (frame odom,
                                              janela em volta do robô)
           /mapa_navegacao                    nav_msgs/OccupancyGrid (/map + previsão)
           /obstaculos_moveis/marcadores      visualization_msgs/MarkerArray (RViz)
"""
import array
import math
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from rclpy.time import Time
from scipy.ndimage import distance_transform_edt
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

# Altura dos pontos da previsão (entre min e max_obstacle_height do costmap)
Z_PREVISAO = 0.3
# Faixas de tempo da grade de custo (cada uma com a sua urgência)
N_NIVEIS = 4
# Maior valor da grade: 99 → custo 251 no costmap. 100 seria letal (254).
CUSTO_MAX = 99


def yaw_do_quaternio(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Trilha:
    """Um objeto móvel acompanhado ao longo dos scans."""

    def __init__(self, ident, t, centro, pontos):
        self.ident = ident
        self.hist = deque()          # (t, cx, cy) do último ~1 s
        self.pontos = pontos         # pontos móveis do último scan (Nx2)
        self.deteccoes = 0
        self.vel = np.zeros(2)
        self.atualizar(t, centro, pontos)

    def atualizar(self, t, centro, pontos):
        self.hist.append((t, centro[0], centro[1]))
        while self.hist and t - self.hist[0][0] > 1.0:
            self.hist.popleft()
        self.pontos = pontos
        self.t_ultimo = t
        self.deteccoes += 1
        if len(self.hist) >= 3:
            h = np.array(self.hist)
            tt = h[:, 0] - h[:, 0].mean()
            den = float((tt * tt).sum())
            if den > 1e-6:
                self.vel = np.array([(tt * (h[:, 1] - h[:, 1].mean())).sum() / den,
                                     (tt * (h[:, 2] - h[:, 2].mean())).sum() / den])

    def duracao(self):
        return self.hist[-1][0] - self.hist[0][0] if self.hist else 0.0

    def centro_previsto(self, t):
        _, cx, cy = self.hist[-1]
        return np.array([cx, cy]) + self.vel * (t - self.t_ultimo)


class PrevisaoObstaculos(Node):

    def __init__(self):
        super().__init__('previsao_obstaculos')
        dp = self.declare_parameter
        self.frame_fixo = dp('frame_fixo', 'odom').value
        self.janela = float(dp('janela_s', 0.6).value)
        self.margem_livre = float(dp('margem_livre', 0.15).value)
        self.alcance_max = float(dp('alcance_max', 6.0).value)
        self.dist_cluster = float(dp('dist_cluster', 0.3).value)
        self.min_pontos = int(dp('min_pontos', 3).value)
        self.dist_associacao = float(dp('dist_associacao', 0.6).value)
        self.min_deteccoes = int(dp('min_deteccoes', 4).value)
        self.vel_min = float(dp('vel_min', 0.12).value)
        # Os obstáculos da prova andam a até 0,38 m/s. Acima de 0,8 m/s é ruído
        # (por exemplo, o robô empurrado numa batida: a odometria não vê e o
        # mundo inteiro parece andar).
        self.vel_max = float(dp('vel_max', 0.8).value)
        self.horizonte = float(dp('horizonte_s', 3.0).value)
        self.passo = float(dp('passo_s', 0.2).value)
        self.tempo_perda = float(dp('tempo_perda_s', 0.8).value)
        # Grade de custo gradual (costmap local). Custo máximo até `raio_nucleo`
        # de um ponto previsto (o robô gira num círculo de 0,36 m) e caindo até
        # zero em `raio_externo`. A janela cobre o costmap local (5 x 5 m).
        self.publicar_custo = bool(dp('publicar_custo', True).value)
        self.lado_custo = float(dp('janela_custo_m', 8.0).value)
        self.res_custo = float(dp('resolucao_custo', 0.05).value)
        self.raio_nucleo = float(dp('raio_nucleo', 0.40).value)
        self.raio_externo = float(dp('raio_externo', 0.85).value)
        self.urgencia_final = float(dp('urgencia_final', 0.5).value)
        # /map + previsão para o costmap global, a cada `periodo_mapa_s`
        self.publicar_mapa = bool(dp('publicar_mapa', True).value)
        self.periodo_mapa = float(dp('periodo_mapa_s', 0.5).value)

        self.tf_buffer = Buffer()
        # Thread própria para a TF: o scan_cb espera a TF do instante exato do
        # scan, e com o executor ocupado ela nunca chegaria.
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
        self.historico = deque()     # scans antigos no frame fixo
        self.fila = deque()          # scans esperando a TF do seu instante
        self.trilhas = []
        self.proximo_id = 0
        self.confirmadas = set()
        # Diagnóstico (log a cada 10 s)
        self.n_scans = self.n_sem_tf = self.n_pontos_moveis = 0
        self.create_timer(10.0, self.log_diagnostico)

        self.pub_nuvem = self.create_publisher(PointCloud2, '/obstaculos_moveis/previsao', 10)
        self.pub_marcadores = self.create_publisher(
            MarkerArray, '/obstaculos_moveis/marcadores', 10)
        self.pub_custo = self.create_publisher(OccupancyGrid, '/obstaculos_moveis/custo', 1)
        self.mapa = None             # último /map recebido
        self.previstos = (np.zeros((0, 2)), np.zeros(0))   # pontos (odom) e tempos
        if self.publicar_mapa:
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
            self.pub_mapa = self.create_publisher(OccupancyGrid, '/mapa_navegacao', latched)
            self.create_subscription(OccupancyGrid, '/map', self.mapa_cb, latched)
            self.create_timer(self.periodo_mapa, self.publicar_mapa_navegacao)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, qos_profile_sensor_data)
        self.get_logger().info(
            'Previsão de obstáculos móveis: janela %.1f s, horizonte %.1f s, frame %s' % (
                self.janela, self.horizonte, self.frame_fixo))

    # ------------------------------------------------------------------
    def log_diagnostico(self):
        self.get_logger().info(
            '10 s: %d scans processados, %d descartados sem TF, %d pontos móveis, '
            '%d trilhas (%d confirmadas)' % (
                self.n_scans, self.n_sem_tf, self.n_pontos_moveis, len(self.trilhas),
                sum(1 for tr in self.trilhas if self.confirmada(tr))))
        self.n_scans = self.n_sem_tf = self.n_pontos_moveis = 0

    def pose_sensor(self, msg):
        """(x, y, yaw) do LiDAR no frame fixo, no instante EXATO do scan, ou None.

        A TF odom → base_link do EKF sai a ~10 Hz e chega DEPOIS do scan (em
        média 0,1 s, às vezes até 1 s). Usar a TF mais recente não serve: com
        o robô girando, um erro de 0,1 s no rumo desloca os pontos e tudo
        pareceria se mover. Por isso o scan espera na fila (scan_cb).
        """
        stamp = Time.from_msg(msg.header.stamp)
        if not self.tf_buffer.can_transform(self.frame_fixo, msg.header.frame_id, stamp):
            return None
        try:
            tf = self.tf_buffer.lookup_transform(self.frame_fixo, msg.header.frame_id, stamp)
        except TransformException:
            return None
        tr = tf.transform
        return tr.translation.x, tr.translation.y, yaw_do_quaternio(tr.rotation)

    def scan_cb(self, msg):
        """Põe o scan na fila e processa, em ordem, os que já têm TF."""
        self.fila.append(msg)
        while self.fila:
            antigo = self.fila[0]
            atraso = (Time.from_msg(msg.header.stamp) -
                      Time.from_msg(antigo.header.stamp)).nanoseconds * 1e-9
            pose = self.pose_sensor(antigo)
            if pose is None:
                if atraso > 1.5:         # a TF não veio: desiste deste scan
                    self.fila.popleft()
                    self.n_sem_tf += 1
                    continue
                break                    # espera a TF chegar (próximo scan)
            self.fila.popleft()
            self.processar(antigo, pose)

    def processar(self, msg, pose):
        t = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        xs, ys, yaw = pose
        self.n_scans += 1
        r = np.asarray(msg.ranges, dtype=float)
        n = len(r)
        ang = msg.angle_min + msg.angle_increment * np.arange(n)
        valido = np.isfinite(r) & (r >= msg.range_min) & (r <= msg.range_max)
        # Até onde cada raio viu espaço livre: o alcance medido; sem retorno
        # (inf) = livre até o alcance máximo; leitura inválida = nada se sabe.
        sem_retorno = np.isposinf(r) | (np.isfinite(r) & (r > msg.range_max))
        livre = np.where(valido, r, np.where(sem_retorno, msg.range_max, 0.0))

        if self.historico and t < self.historico[-1][0]:
            self.historico.clear()       # o tempo voltou (reset da simulação)
            self.trilhas = []
        self.historico.append((t, xs, ys, yaw, msg.angle_min, msg.angle_increment, livre))
        while self.historico and t - self.historico[0][0] > self.janela + 0.5:
            self.historico.popleft()

        referencia = None
        for antigo in self.historico:
            if antigo[0] <= t - self.janela:
                referencia = antigo
        moveis = np.zeros((0, 2))
        if referencia is not None and t - referencia[0] < self.janela + 0.4:
            moveis = self.pontos_moveis(r, ang, valido, xs, ys, yaw, referencia)
        self.n_pontos_moveis += len(moveis)

        self.acompanhar(t, self.agrupar(moveis))
        self.publicar(msg.header.stamp, t, xs, ys)

    def pontos_moveis(self, r, ang, valido, xs, ys, yaw, ref):
        """Pontos que estão onde o scan de referência via espaço livre."""
        _, xr, yr, yawr, amin, inc, livre_ref = ref
        sel = valido & (r < self.alcance_max)
        if not sel.any():
            return np.zeros((0, 2))
        px = xs + r[sel] * np.cos(ang[sel] + yaw)
        py = ys + r[sel] * np.sin(ang[sel] + yaw)
        # O mesmo ponto visto do LiDAR na pose de referência
        dx, dy = px - xr, py - yr
        rho = np.hypot(dx, dy)
        phi = np.mod(np.arctan2(dy, dx) - yawr - amin, 2.0 * math.pi)
        nref = len(livre_ref)
        idx = np.rint(phi / inc).astype(int) % nref
        # Menor alcance livre entre o raio mais próximo e os dois vizinhos:
        # evita falsos positivos na borda dos objetos e em paredes rasantes.
        livre = np.minimum(np.minimum(livre_ref[idx], livre_ref[(idx - 1) % nref]),
                           livre_ref[(idx + 1) % nref])
        movel = livre > rho + self.margem_livre
        return np.column_stack([px[movel], py[movel]])

    def agrupar(self, pts):
        """Grupos de pontos móveis vizinhos (ordem do scan)."""
        if len(pts) < self.min_pontos:
            return []
        grupos, atual = [], [pts[0]]
        for p_ant, p in zip(pts[:-1], pts[1:]):
            if np.hypot(*(p - p_ant)) <= self.dist_cluster:
                atual.append(p)
            else:
                grupos.append(np.array(atual))
                atual = [p]
        grupos.append(np.array(atual))
        # O scan dá a volta: junta o último grupo com o primeiro se encostam
        if len(grupos) > 1 and np.hypot(*(grupos[0][0] - grupos[-1][-1])) <= self.dist_cluster:
            grupos[0] = np.vstack([grupos.pop(), grupos[0]])
        # Junta grupos do mesmo objeto (centros próximos)
        unidos = []
        for g in grupos:
            c = g.mean(axis=0)
            for i, u in enumerate(unidos):
                if np.hypot(*(u.mean(axis=0) - c)) < 0.6:
                    unidos[i] = np.vstack([u, g])
                    break
            else:
                unidos.append(g)
        return [g for g in unidos if len(g) >= self.min_pontos]

    def acompanhar(self, t, grupos):
        livres = list(self.trilhas)
        for g in grupos:
            c = g.mean(axis=0)
            melhor, dmin = None, self.dist_associacao
            for tr in livres:
                d = float(np.hypot(*(tr.centro_previsto(t) - c)))
                if d < dmin:
                    melhor, dmin = tr, d
            if melhor is not None:
                melhor.atualizar(t, c, g)
                livres.remove(melhor)
            else:
                self.trilhas.append(Trilha(self.proximo_id, t, c, g))
                self.proximo_id += 1
        self.trilhas = [tr for tr in self.trilhas if t - tr.t_ultimo <= self.tempo_perda]

    def confirmada(self, tr):
        v = float(np.hypot(*tr.vel))
        return (tr.deteccoes >= self.min_deteccoes and tr.duracao() >= 0.4
                and self.vel_min <= v <= self.vel_max)

    def publicar(self, stamp, t, xs, ys):
        pontos = []
        tempos_pontos = []
        marcadores = MarkerArray()
        apagar = Marker()
        apagar.action = Marker.DELETEALL
        marcadores.markers.append(apagar)
        tempos = np.arange(0.0, self.horizonte + 1e-6, self.passo)
        for tr in self.trilhas:
            if not self.confirmada(tr) or t - tr.t_ultimo > 0.3:
                continue
            if tr.ident not in self.confirmadas:
                self.confirmadas.add(tr.ident)
                self.get_logger().info('Obstáculo móvel #%d em (%.2f, %.2f), %.2f m/s' % (
                    tr.ident, tr.hist[-1][1], tr.hist[-1][2], float(np.hypot(*tr.vel))))
            # Pontos do objeto deslocados ao longo do tempo (faixa varrida)
            atraso = t - tr.t_ultimo
            for dt in tempos:
                desloc = tr.vel * (dt + atraso)
                for p in tr.pontos:
                    pontos.append((p[0] + desloc[0], p[1] + desloc[1], Z_PREVISAO))
                    tempos_pontos.append(dt)
            marcadores.markers.append(self.seta(tr, stamp))

        cab = Header()
        cab.stamp = stamp
        cab.frame_id = self.frame_fixo
        self.pub_nuvem.publish(point_cloud2.create_cloud_xyz32(cab, pontos))
        self.pub_marcadores.publish(marcadores)
        xy = np.array(pontos, dtype=float).reshape(-1, 3)[:, :2]
        self.previstos = (xy, np.array(tempos_pontos, dtype=float))
        if self.publicar_custo:
            res = self.res_custo
            n = int(round(self.lado_custo / res))
            ox = math.floor((xs - self.lado_custo / 2.0) / res) * res
            oy = math.floor((ys - self.lado_custo / 2.0) / res) * res
            grade = self.grade_custo(ox, oy, res, n, n, *self.previstos)
            msg = OccupancyGrid()
            msg.header = cab
            msg.info.map_load_time = cab.stamp
            msg.info.resolution = res
            msg.info.width = n
            msg.info.height = n
            msg.info.origin.position.x = float(ox)
            msg.info.origin.position.y = float(oy)
            msg.info.origin.orientation.w = 1.0
            msg.data = array.array('b', grade.tobytes())
            self.pub_custo.publish(msg)

    def grade_custo(self, ox, oy, res, nx, ny, pts, tempos):
        """Grade ny x nx (int8, 0 a 99) com o custo da previsão.

        custo(célula) = máximo, entre os pontos previstos p, de
            urgência(t_p) · f(distância até p)
        com f = 1 até raio_nucleo, caindo em linha reta até 0 em raio_externo.
        Os tempos são agrupados em N_NIVEIS faixas; cada faixa usa uma
        transformada de distância (scipy) só no retângulo em volta dos pontos.
        `pts` já no frame da grade, cuja origem (canto) é (ox, oy).
        """
        grade = np.zeros((ny, nx), dtype=np.float32)
        if len(pts):
            ix = np.floor((pts[:, 0] - ox) / res).astype(int)
            iy = np.floor((pts[:, 1] - oy) / res).astype(int)
            dentro = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
            ix, iy, tt = ix[dentro], iy[dentro], tempos[dentro]
        if len(pts) and len(ix):
            nivel = np.minimum((tt / max(self.horizonte, 1e-6) * N_NIVEIS).astype(int),
                               N_NIVEIS - 1)
            borda = int(math.ceil(self.raio_externo / res)) + 1
            x0, x1 = max(ix.min() - borda, 0), min(ix.max() + borda + 1, nx)
            y0, y1 = max(iy.min() - borda, 0), min(iy.max() + borda + 1, ny)
            sub = grade[y0:y1, x0:x1]
            faixa = max(self.raio_externo - self.raio_nucleo, 1e-6)
            for k in range(N_NIVEIS):
                sel = nivel <= k         # pontos que chegam até o fim da faixa k
                if not sel.any():
                    continue
                livre = np.ones(sub.shape, dtype=bool)
                livre[iy[sel] - y0, ix[sel] - x0] = False
                dist = distance_transform_edt(livre) * res
                urg = 1.0 - (1.0 - self.urgencia_final) * k / max(N_NIVEIS - 1, 1)
                np.maximum(sub, urg * np.clip((self.raio_externo - dist) / faixa, 0.0, 1.0),
                           out=sub)
        return np.rint(grade * CUSTO_MAX).astype(np.int8)

    # ------------------------------------------------------------------
    def mapa_cb(self, msg):
        self.mapa = msg
        self.publicar_mapa_navegacao()

    def publicar_mapa_navegacao(self):
        """Publica /map com a previsão somada (célula = máximo dos dois).

        Paredes (100) continuam letais, desconhecido (-1) continua desconhecido
        se a previsão não passa por ali. Sem /map ainda, não publica nada.
        """
        mapa = self.mapa
        if mapa is None:
            return
        info = mapa.info
        nx, ny = info.width, info.height
        dados = np.frombuffer(array.array('b', mapa.data).tobytes(), dtype=np.int8)
        saida = dados.copy()
        pts, tempos = self.previstos
        if len(pts) and abs(info.origin.orientation.z) < 1e-6:
            pts_mapa = self.para_frame(pts, mapa.header.frame_id)
            if pts_mapa is not None:
                faixa = self.grade_custo(info.origin.position.x, info.origin.position.y,
                                         info.resolution, nx, ny, pts_mapa, tempos).ravel()
                maior = faixa > saida
                saida[maior] = faixa[maior]
        msg = OccupancyGrid()
        msg.header.frame_id = mapa.header.frame_id
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info = info
        msg.data = array.array('b', saida.tobytes())
        self.pub_mapa.publish(msg)

    def para_frame(self, pts, frame):
        """Pontos do frame fixo (odom) para `frame` (map), pela TF mais recente."""
        if frame == self.frame_fixo:
            return pts
        try:
            tf = self.tf_buffer.lookup_transform(frame, self.frame_fixo, Time())
        except TransformException:
            return None
        tr = tf.transform
        yaw = yaw_do_quaternio(tr.rotation)
        c, s = math.cos(yaw), math.sin(yaw)
        return np.column_stack([tr.translation.x + c * pts[:, 0] - s * pts[:, 1],
                                tr.translation.y + s * pts[:, 0] + c * pts[:, 1]])

    def seta(self, tr, stamp):
        m = Marker()
        m.header.frame_id = self.frame_fixo
        m.header.stamp = stamp
        m.ns, m.id = 'obstaculos_moveis', tr.ident
        m.type, m.action = Marker.ARROW, Marker.ADD
        _, cx, cy = tr.hist[-1]
        fim = np.array([cx, cy]) + tr.vel * self.horizonte
        m.points = [Point(x=cx, y=cy, z=Z_PREVISAO), Point(x=float(fim[0]), y=float(fim[1]), z=Z_PREVISAO)]
        m.scale.x, m.scale.y, m.scale.z = 0.06, 0.15, 0.2
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.2, 0.8, 0.9
        m.lifetime = Duration(seconds=0.5).to_msg()
        return m


def main():
    rclpy.init()
    node = PrevisaoObstaculos()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
