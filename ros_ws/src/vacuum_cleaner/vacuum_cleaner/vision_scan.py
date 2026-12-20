import math

import numpy as np

#: Os quatro sensores, no robô.
SENSOR_NAMES = ('visionSensorFront', 'visionSensorLeft',
                'visionSensorBack', 'visionSensorRight')
SCRIPT_ALIAS = 'vacuumScan'
#: Do /myRobot (frente +y, direita +x) para base_link (frente +x, esquerda +y).
ROBOT_TO_BASE = np.array([[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])

_SCRIPT = '''
function scan(sensors, regions)
    for i, h in ipairs(sensors) do
        sim.handleVisionSensor(h)
    end
    local out = {}
    for i, h in ipairs(sensors) do
        local r = regions[i]
        out[i] = sim.getVisionSensorDepth(h, 1, {0, r[1]}, {r[2], r[3]})
    end
    return sim.getSimulationTime(), out
end
'''


class Sensor:
    """Geometria fixa de um sensor de visão em base_link."""

    def __init__(self, name, matrix, width, height, fov, near, far, beam):
        """``matrix``: 3x4 do sensor em base_link; ``fov`` e ``beam`` em rad."""
        m = np.asarray(matrix, float).reshape(3, 4)
        self.name = name
        self.rot, self.origin = m[:, :3], m[:, 3]
        self.width, self.height = int(width), int(height)
        self.fov, self.near, self.far = float(fov), float(near), float(far)
        # O ângulo de visão do CoppeliaSim vale para o lado maior da imagem.
        f = (max(self.width, self.height) / 2.0) / math.tan(self.fov / 2.0)
        j, u = np.mgrid[0:self.height, 0:self.width]
        cx, cy = (self.width - 1) / 2.0, (self.height - 1) / 2.0
        # Raio de cada pixel no frame do sensor, com z = 1 (profundidade 1 m).
        ray = np.stack([-(u - cx) / f, (j - cy) / f, np.ones(u.shape)], -1)
        ray = ray @ self.rot.T                       # em base_link
        elev = np.arctan2(ray[..., 2], np.hypot(ray[..., 0], ray[..., 1]))
        sel = np.abs(elev) <= beam
        if not sel.any():
            raise ValueError(
                f'{name}: nenhum pixel com raio horizontal (|elevação| <= '
                f'{math.degrees(beam):.1f} graus); o sensor está muito inclinado?')
        rows = np.nonzero(sel.any(axis=1))[0]
        self.row0, self.rows = int(rows[0]), int(rows[-1] - rows[0] + 1)
        sel = sel[self.row0:self.row0 + self.rows]
        self.index = np.flatnonzero(sel)             # na faixa, achatada
        self.rays = ray[self.row0:self.row0 + self.rows].reshape(-1, 3)[self.index]

    @property
    def region(self):
        """[primeira linha, largura, número de linhas] da faixa lida."""
        return [self.row0, self.width, self.rows]

    def points(self, strip):
        """Profundidades da faixa (bytes ou array) -> pontos (n, 3) em base_link."""
        d = np.frombuffer(strip, np.float32) if isinstance(strip, (bytes, bytearray)) \
            else np.asarray(strip, np.float32).ravel()
        if d.size != self.width * self.rows:
            raise ValueError(f'{self.name}: faixa com {d.size} valores, '
                             f'esperava {self.width * self.rows}')
        d = d[self.index].astype(float)
        ok = (d > self.near * 1.001) & (d < self.far * 0.999)
        return self.origin + d[ok, None] * self.rays[ok]


class ScanBuilder:
    """Junta os pontos dos sensores num scan de 360 graus em laser_link."""

    def __init__(self, sensors, density=1.0, range_min=0.05, range_max=None):
        """``density``: feixes por grau (1 = 360 feixes)."""
        self.sensors = list(sensors)
        self.n = max(8, int(round(360.0 * density)))
        self.angle_increment = 2.0 * math.pi / self.n
        self.angle_min = -math.pi
        self.angle_max = self.angle_min + (self.n - 1) * self.angle_increment
        #: laser_link: o centro do robô, na altura média dos sensores.
        self.origin = np.array(
            [0.0, 0.0, float(np.mean([s.origin[2] for s in self.sensors]))])
        self.range_min = float(range_min)
        self.range_max = float(range_max if range_max is not None
                               else min(s.far for s in self.sensors))
        # Os sensores ficam fora do centro, então o ângulo que cada um cobre,
        # visto de laser_link, muda com a distância (paralaxe). ``seen``: algum
        # sensor vê o feixe a alguma distância (o que falta é um vão de
        # verdade). ``covered``: algum sensor vê o feixe a 1 m e no fundo; só
        # nesses um feixe sem eco vira +inf (livre), nos outros fica NaN, para
        # não limpar no mapa um canto que nenhum sensor viu.
        self.seen = np.zeros(self.n, bool)
        perto, longe = np.zeros(self.n, bool), np.zeros(self.n, bool)
        for s in self.sensors:
            perto[self._bins(s.origin + 1.0 * s.rays)] = True
            longe[self._bins(s.origin + s.far * 0.9 * s.rays)] = True
            for dist in (0.3, 1.0, 3.0, s.far * 0.9):
                self.seen[self._bins(s.origin + dist * s.rays)] = True
        self.covered = perto & longe
        self.empty = np.where(self.covered, np.inf, np.nan)

    def _bins(self, pts):
        rel = pts[:, :2] - self.origin[:2]
        a = np.arctan2(rel[:, 1], rel[:, 0])
        return np.floor((a - self.angle_min) / self.angle_increment + 0.5).astype(int) % self.n

    def ranges(self, strips):
        """Faixas de profundidade, na ordem de ``sensors`` -> lista de alcances."""
        out = self.empty.copy()
        best = np.full(self.n, np.inf)
        for s, strip in zip(self.sensors, strips):
            pts = s.points(strip)
            if not len(pts):
                continue
            r = np.hypot(pts[:, 0] - self.origin[0], pts[:, 1] - self.origin[1])
            ok = (r >= self.range_min) & (r <= self.range_max)
            np.minimum.at(best, self._bins(pts[ok]), r[ok])
        hit = np.isfinite(best)
        out[hit] = best[hit]
        return out.tolist()

    def coverage_gaps(self):
        """Intervalos [graus] sem nenhum sensor, para avisar no log."""
        gaps, start = [], None
        for i in range(self.n + 1):
            livre = not self.seen[i % self.n]
            if livre and start is None:
                start = i
            elif not livre and start is not None:
                a = math.degrees(self.angle_min + start * self.angle_increment)
                b = math.degrees(self.angle_min + (i - 1) * self.angle_increment)
                gaps.append((round(a), round(b)))
                start = None
        return gaps


# ----------------------------------------------------------------- na cena
def remove_leftovers(sim, robot_path='/myRobot'):
    """Tira o script deixado por uma execução que não terminou bem."""
    restos = []
    k = 0
    while True:
        h = sim.getObject(f'{robot_path}/{SCRIPT_ALIAS}', {'index': k, 'noError': True})
        if h < 0:
            break
        restos.append(h)
        k += 1
    if restos:
        sim.removeObjects(restos)
    return len(restos)


def create(sim, robot, density=1.0, beam=math.radians(1.0), robot_path='/myRobot'):
    """Acha os sensores, cria o script e devolve (script, handles, ScanBuilder).

    Os sensores passam a ser renderizados só quando o script pede (explicit
    handling): sem isso, o CoppeliaSim renderiza os quatro a cada passo.
    """
    handles, sensors = [], []
    for nome in SENSOR_NAMES:
        h = sim.getObject(f'{robot_path}/{nome}', {'noError': True})
        if h < 0:
            raise RuntimeError(f'a cena não tem {robot_path}/{nome}')
        if not sim.getObjectInt32Param(h, sim.visionintparam_perspective_operation):
            raise RuntimeError(f'{nome} precisa ser um sensor de visão em perspectiva')
        m = np.array(sim.getObjectMatrix(h, robot)).reshape(3, 4)
        m = np.hstack([ROBOT_TO_BASE @ m[:, :3], (ROBOT_TO_BASE @ m[:, 3])[:, None]])
        sensors.append(Sensor(
            nome, m,
            sim.getObjectInt32Param(h, sim.visionintparam_resolution_x),
            sim.getObjectInt32Param(h, sim.visionintparam_resolution_y),
            sim.getObjectFloatParam(h, sim.visionfloatparam_perspective_angle),
            sim.getObjectFloatParam(h, sim.visionfloatparam_near_clipping),
            sim.getObjectFloatParam(h, sim.visionfloatparam_far_clipping),
            beam))
        sim.setExplicitHandling(h, 1)
        handles.append(h)
    script = sim.createScript(sim.scripttype_customization, _SCRIPT, 0, 'lua')
    sim.setObjectParent(script, robot, True)
    sim.setObjectAlias(script, SCRIPT_ALIAS)
    # Recém-criado, o script só roda no próximo ciclo do CoppeliaSim; sem
    # isto, a primeira chamada a scan falha com "script is not initialized".
    sim.initScript(script)
    return script, handles, ScanBuilder(sensors, density)


def remove(sim, script, handles):
    """Tira o script e devolve os sensores ao modo normal (renderizados a cada passo)."""
    for h in handles:
        sim.setExplicitHandling(h, 0)
    sim.removeObjects([script])
