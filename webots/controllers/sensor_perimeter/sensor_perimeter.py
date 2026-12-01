"""Isola: contorno dell’ostacolo centrale secondo il PDF, pp. 31–32."""

import time
import tkinter as tk
from math import ceil, copysign, floor, cos, degrees, hypot, pi, radians, sin
from statistics import median

from controller import Supervisor, Keyboard


class DoorController:
    """Animate a DEF-named Door node while keeping its hinge corner fixed."""

    def __init__(self, node, opening_angle=pi / 2.0, angular_step=0.04, hinge_offset=None):
        self.translation = node.getField("translation")
        self.rotation = node.getField("rotation")
        size_field = node.getField("size")
        if self.translation is None or self.rotation is None or size_field is None:
            raise RuntimeError("Door PROTO must expose translation, rotation, and size fields")

        size = size_field.getSFVec3f()
        self.half_length = size[0] / 2.0
        self.half_thickness = size[1] / 2.0
        self.closed_position = self.translation.getSFVec3f()
        self.closed_rotation = self.rotation.getSFRotation()
        if abs(self.closed_rotation[2]) < 0.999:
            raise ValueError("DoorController expects a vertical Z-axis hinge")

        # Local vector from hinge to panel center. Default hinge: negative-X,
        # negative-Y corner of the panel (the inner wall face in SquareDoor).
        self.hinge_offset = hinge_offset or (self.half_length, self.half_thickness)
        self.closed_angle = self.closed_rotation[3]
        self.open_angle = self.closed_angle + opening_angle
        cosine = cos(self.closed_angle)
        sine = sin(self.closed_angle)
        dx, dy = self.hinge_offset
        self.hinge_x = self.closed_position[0] - (dx * cosine - dy * sine)
        self.hinge_y = self.closed_position[1] - (dx * sine + dy * cosine)
        self.angle = self.closed_angle
        self.target_angle = self.closed_angle
        self.angular_step = abs(angular_step)

    def open_door(self):
        """Start opening the door; call update() on each simulation step."""
        self.target_angle = self.open_angle

    def close_door(self):
        """Start closing the door; call update() on each simulation step."""
        self.target_angle = self.closed_angle

    def update(self):
        """Advance the door toward its target angle. Returns True while it moves."""
        difference = self.target_angle - self.angle
        if abs(difference) < 1e-9:
            return False

        self.angle += copysign(min(abs(difference), self.angular_step), difference)
        cosine = cos(self.angle)
        sine = sin(self.angle)
        dx, dy = self.hinge_offset
        self.translation.setSFVec3f([
            self.hinge_x + dx * cosine - dy * sine,
            self.hinge_y + dx * sine + dy * cosine,
            self.closed_position[2],
        ])
        self.rotation.setSFRotation([0.0, 0.0, 1.0, self.angle])
        return True


PALETTE = (
    "#1f78b4",  # blu
    "#33a02c",  # verde
    "#ff7f00",  # arancio
    "#6a3d9a",  # viola
    "#e31a1c",  # rosso
    "#008b8b",  # ciano scuro
    "#d2691e",  # marrone
    "#ff1493",  # rosa
)


def _distanza_dalla_retta(punto, a, b):
    """Distanza perpendicolare di un punto dalla retta che passa per AB."""
    lunghezza = hypot(b[0] - a[0], b[1] - a[1])
    if lunghezza == 0:
        return hypot(punto[0] - a[0], punto[1] - a[1])
    area = abs(
        (b[0] - a[0]) * (punto[1] - a[1])
        - (b[1] - a[1]) * (punto[0] - a[0])
    )
    return area / lunghezza


def _collineari(a, b, c, d, tolleranza):
    """Vero se i segmenti AB e CD giacciono sulla stessa retta entro la tolleranza."""
    return max(
        _distanza_dalla_retta(c, a, b),
        _distanza_dalla_retta(d, a, b),
        _distanza_dalla_retta(a, c, d),
        _distanza_dalla_retta(b, c, d),
    ) <= tolleranza


def _incontro(a, b, c, d, tolleranza):
    """Punto in comune tra AB e CD, oppure None.

    Conta incrocio a X, contatto su un estremo e sovrapposizione. Restituisce
    il punto più lontano da A nella zona di contatto, così il chiamante può
    scartare i contatti troppo vicini al punto di partenza.
    """
    # Segmenti sulla stessa retta (entro tolleranza): sovrapposizione.
    if _collineari(a, b, c, d, tolleranza):
        lunghezza = hypot(b[0] - a[0], b[1] - a[1])
        if lunghezza == 0:
            return None
        ux, uy = (b[0] - a[0]) / lunghezza, (b[1] - a[1]) / lunghezza
        inizio_c = (c[0] - a[0]) * ux + (c[1] - a[1]) * uy
        fine_c = (d[0] - a[0]) * ux + (d[1] - a[1]) * uy
        inizio = max(0.0, min(inizio_c, fine_c))
        fine = min(lunghezza, max(inizio_c, fine_c))
        if fine <= inizio + 1e-6:
            return None
        t = fine if fine > 0 else inizio
        return a[0] + t * ux, a[1] + t * uy

    rx, ry = b[0] - a[0], b[1] - a[1]
    sx, sy = d[0] - c[0], d[1] - c[1]
    denominatore = rx * sy - ry * sx
    if abs(denominatore) < 1e-12:  # paralleli ma non sulla stessa retta
        return None

    dx, dy = c[0] - a[0], c[1] - a[1]
    t = (dx * sy - dy * sx) / denominatore
    u = (dx * ry - dy * rx) / denominatore
    if not (0.0 <= t <= 1.0 and 0.0 <= u <= 1.0):
        return None

    return a[0] + t * rx, a[1] + t * ry


def _tempo_testo(secondi):
    minuti, restanti = divmod(max(0.0, secondi), 60)
    return f"{int(minuti):02d}:{restanti:04.1f}"


class Trail:
    """Una traccia con colore, punti, timer e riga di legenda."""

    def __init__(self, color, start_time):
        self.color = color
        self.points = []
        self.start_time = start_time
        self.elapsed = 0.0
        self.drawn_until = 0
        self.legend_frame = None
        self.legend_label = None
        self.index = 0


class TrajectoryView:
    """Tracker Tkinter non bloccante con vista auto-fit."""

    def __init__(
        self, arena_size=6.0, pixels_per_meter=90, cell_size=0.25,
        line_tolerance=0.002, min_step=0.005, obstacle_quantum=0.05,
        contact_ignore=0.01, view_margin=0.5,
    ):
        self.arena_size = arena_size
        self.size = round(arena_size * pixels_per_meter)
        self.cell_size = cell_size
        self.line_tolerance = line_tolerance
        self.min_step = min_step
        self.obstacle_quantum = obstacle_quantum
        self.contact_ignore = contact_ignore
        self.view_margin = view_margin

        meta = arena_size / 2.0
        self._view_min_x = -meta
        self._view_max_x = meta
        self._view_min_y = -meta
        self._view_max_y = meta
        self._view_dirty = False

        self.closed = False
        self._segments = []  # (a, b, trail), indicizzati in _grid
        self._grid = {}  # cella -> insieme di indici di _segments
        self._trails = []
        self._current = None
        self._in_contact = False
        self._contact_split = False
        self._obstacles = {}  # ostacoli vicini persistenti: chiave -> (x, y)
        self._far_obstacles = {}  # echi lontani dell'ultima scansione: chiave -> (x, y)
        self._obstacles_drawn = set()
        self._debug_points = []
        self._last_draw = 0.0
        self._pose = (0.0, 0.0, 0.0)
        self._start_time = None
        self._elapsed = 0.0

        self.root = tk.Tk()
        self.root.title("Tracker Pioneer3dx")
        self.root.protocol("WM_DELETE_WINDOW", self._close)

        contenitore = tk.Frame(self.root)
        contenitore.pack(fill="both", expand=True, padx=8, pady=8)

        self.canvas = tk.Canvas(contenitore, width=self.size, height=self.size, bg="white")
        self.canvas.pack(side="left")
        self._draw_grid()
        self.robot_marker = self.canvas.create_polygon(
            [0, 0], fill="#e31a1c", outline="#8b0000", tags="robot"
        )

        pannello = tk.Frame(contenitore, width=300, height=self.size)
        pannello.pack(side="left", fill="y", padx=(10, 0))
        pannello.pack_propagate(False)

        self.status = tk.Label(pannello, text="", anchor="w", justify="left")
        self.status.pack(fill="x", pady=(0, 10))

        tk.Label(
            pannello, text="LEGENDA", anchor="w",
            font=("TkDefaultFont", 10, "bold"),
        ).pack(fill="x")
        tk.Label(
            pannello, text="colore · inizio · durata", anchor="w",
            font=("TkDefaultFont", 8),
        ).pack(fill="x", pady=(0, 4))

        self.legend = tk.Frame(pannello)
        self.legend.pack(fill="x", pady=(0, 10))
        self._crea_riga_ostacoli()

        tk.Button(pannello, text="Cancella traccia", command=self.clear).pack(fill="x")
        self._redraw()
        self.root.update_idletasks()

    def _to_canvas(self, x, y):
        """Converte metri del mondo in pixel, con vista auto-fit e Y verso l'alto."""
        larghezza = max(
            self._view_max_x - self._view_min_x,
            self._view_max_y - self._view_min_y,
            1e-9,
        )
        scala = self.size / larghezza
        centro_x = (self._view_min_x + self._view_max_x) / 2.0
        centro_y = (self._view_min_y + self._view_max_y) / 2.0
        return (
            self.size / 2.0 + (x - centro_x) * scala,
            self.size / 2.0 - (y - centro_y) * scala,
        )

    def _aggiorna_vista(self, x, y, margine=None):
        """Allarga la vista se il punto si avvicina ai bordi.

        Il nuovo bordo lascia il punto a ``margine`` dal bordo, ma la vista
        viene allargata solo quando il punto arriva a metà margine: così non
        si ridisegna tutto a ogni singolo passo senza perdere il margine.
        Restituisce True se la vista è cambiata.
        """
        margine = self.view_margin if margine is None else margine
        soglia = margine / 2.0
        cambiata = False
        if x < self._view_min_x + soglia:
            self._view_min_x = x - margine
            cambiata = True
        if x > self._view_max_x - soglia:
            self._view_max_x = x + margine
            cambiata = True
        if y < self._view_min_y + soglia:
            self._view_min_y = y - margine
            cambiata = True
        if y > self._view_max_y - soglia:
            self._view_max_y = y + margine
            cambiata = True
        if cambiata:
            self._view_dirty = True
        return cambiata

    def _draw_grid(self):
        passo = 0.5
        x_inizio = floor(self._view_min_x / passo) * passo
        x_fine = ceil(self._view_max_x / passo) * passo
        y_inizio = floor(self._view_min_y / passo) * passo
        y_fine = ceil(self._view_max_y / passo) * passo
        for i in range(round((x_fine - x_inizio) / passo) + 1):
            valore = x_inizio + i * passo
            x, y0 = self._to_canvas(valore, y_inizio)
            _, y1 = self._to_canvas(valore, y_fine)
            colore = "#888888" if abs(valore) < 1e-9 else "#e0e0e0"
            self.canvas.create_line(x, y0, x, y1, fill=colore, tags="grid")
        for i in range(round((y_fine - y_inizio) / passo) + 1):
            valore = y_inizio + i * passo
            x0, y = self._to_canvas(x_inizio, valore)
            x1, _ = self._to_canvas(x_fine, valore)
            colore = "#888888" if abs(valore) < 1e-9 else "#e0e0e0"
            self.canvas.create_line(x0, y, x1, y, fill=colore, tags="grid")
        meta = self.arena_size / 2.0
        x0, y0 = self._to_canvas(-meta, meta)
        x1, y1 = self._to_canvas(meta, -meta)
        self.canvas.create_rectangle(
            x0, y0, x1, y1, outline="#444444", width=2, tags="grid"
        )

    def _marker_coords(self, x, y, yaw):
        forma = [(0.24, 0.0), (-0.16, 0.13), (-0.16, -0.13)]
        cosine, seno = cos(yaw), sin(yaw)
        coordinate = []
        for dx, dy in forma:
            coordinate.extend(
                self._to_canvas(x + dx * cosine - dy * seno, y + dx * seno + dy * cosine)
            )
        return coordinate

    def _cell_keys(self, x0, x1, y0, y1):
        return [
            (ix, iy)
            for ix in range(floor(x0 / self.cell_size), floor(x1 / self.cell_size) + 1)
            for iy in range(floor(y0 / self.cell_size), floor(y1 / self.cell_size) + 1)
        ]

    def _add_segment(self, a, b):
        sid = len(self._segments)
        self._segments.append((a, b, self._current))
        for key in self._cell_keys(
            min(a[0], b[0]), max(a[0], b[0]), min(a[1], b[1]), max(a[1], b[1])
        ):
            self._grid.setdefault(key, set()).add(sid)

    def _incontra_disegnato(self, a, b):
        """Restituisce (punto, sid, traccia, valido), oppure None se non c'è contatto.

        ``valido=False`` indica un contatto reale ma troppo vicino al punto di
        partenza della traccia corrente: non deve creare un nuovo colore, ma
        serve a mantenere lo stato "sono ancora a contatto" ed evitare che il
        filtro generi ripartenze multiple mentre il robot ripercorre la linea.

        Il filtro dei 2 segmenti più recenti si applica solo alla traccia
        corrente: i segmenti delle tracce precedenti sono già "disegnati" e
        devono poter essere incontrati subito.
        """
        candidati = set()
        for key in self._cell_keys(
            min(a[0], b[0]), max(a[0], b[0]), min(a[1], b[1]), max(a[1], b[1])
        ):
            candidati.update(self._grid.get(key, ()))
        if self._current is not None and self._current.points:
            partenza = self._current.points[0]
        else:
            partenza = a
        ultimo_corrente = len(self._segments) - 2
        ignorato = None
        for sid in sorted(candidati):
            c, d, trail = self._segments[sid]
            if trail is self._current and sid >= ultimo_corrente:
                continue
            punto = _incontro(a, b, c, d, self.line_tolerance)
            if punto is None:
                continue
            if hypot(punto[0] - partenza[0], punto[1] - partenza[1]) <= self.contact_ignore:
                if ignorato is None:
                    ignorato = (punto, sid, trail)
                continue
            return punto, sid, trail, True
        if ignorato is not None:
            return ignorato[0], ignorato[1], ignorato[2], False
        return None

    def _crea_riga_ostacoli(self):
        self._obstacle_row = tk.Frame(self.legend)
        self._obstacle_row.pack(fill="x", pady=1)
        tk.Label(
            self._obstacle_row, text="  ", bg="#333333", width=2, relief="groove"
        ).pack(side="left", padx=(0, 2))
        tk.Label(
            self._obstacle_row, text="  ", bg="#c8c8c8", width=2, relief="groove"
        ).pack(side="left", padx=(0, 4))
        self.obstacle_label = tk.Label(
            self._obstacle_row, text="Ostacoli: 0 vicini · 0 lontani", anchor="w"
        )
        self.obstacle_label.pack(side="left", fill="x", expand=True)

    def _aggiungi_legenda_traccia(self, trail, indice):
        riga = tk.Frame(self.legend)
        riga.pack(fill="x", pady=1, before=self._obstacle_row)
        tk.Label(
            riga, text="  ", bg=trail.color, width=2, relief="groove"
        ).pack(side="left", padx=(0, 4))
        etichetta = tk.Label(
            riga, text="", anchor="w", justify="left", font=("TkDefaultFont", 8)
        )
        etichetta.pack(side="left", fill="x", expand=True)
        trail.legend_frame = riga
        trail.legend_label = etichetta
        self._aggiorna_legenda(indice, trail)

    def _aggiorna_legenda(self, indice, trail):
        if trail.legend_label is None:
            return
        trail.legend_label.config(
            text=(
                f"Traccia {indice}  ·  inizio {_tempo_testo(trail.start_time)}\n"
                f"          durata {_tempo_testo(trail.elapsed)}"
            )
        )

    def _nuova_traccia(self, now):
        indice = len(self._trails) + 1
        trail = Trail(PALETTE[(indice - 1) % len(PALETTE)], now)
        trail.index = indice
        self._trails.append(trail)
        self._current = trail
        self._aggiungi_legenda_traccia(trail, indice)

    def _chiudi_traccia(self, now):
        self._current.elapsed = max(0.0, now - self._current.start_time)
        self._aggiorna_legenda(self._current.index, self._current)
        self._current = None

    def _disegna_ostacolo(self, x, y, vicino=True):
        px, py = self._to_canvas(x, y)
        if vicino:
            raggio, riempimento, bordo = 2.5, "#333333", "#111111"
            tags = ("obstacle", "obstacle_near")
        else:
            raggio, riempimento, bordo = 2.0, "#c8c8c8", "#999999"
            tags = ("obstacle", "obstacle_far")
        self.canvas.create_oval(
            px - raggio, py - raggio, px + raggio, py + raggio,
            fill=riempimento, outline=bordo, tags=tags,
        )

    def _aggiorna_etichetta_ostacoli(self):
        self.obstacle_label.config(
            text=(
                f"Ostacoli: {len(self._obstacles)} vicini · "
                f"{len(self._far_obstacles)} lontani"
            )
        )

    def _disegna_debug(self, x, y):
        px, py = self._to_canvas(x, y)
        self.canvas.create_oval(
            px - 5, py - 5, px + 5, py + 5,
            outline="#d81b60", width=2, tags="debug_contact",
        )

    def _debug_contatto(self, x, y, sid, trail):
        self._debug_points.append((x, y))
        if len(self._debug_points) > 50:
            del self._debug_points[:-50]
        self._disegna_debug(x, y)
        print(
            f"[CONTATTO] x={x:.3f} y={y:.3f} con Traccia {trail.index} "
            f"(segmento {sid})",
            flush=True,
        )

    def add_obstacles(self, points):
        """Aggiorna ostacoli vicini (persistenti) ed echi lontani (transitori)."""
        if self.closed:
            return

        nuovi_vicini = []
        lontani_correnti = {}
        vista_cambiata = False

        for punto in points:
            if len(punto) == 2:
                x, y = punto
                vicino = True
            else:
                x, y, vicino = punto
            chiave = (
                round(x / self.obstacle_quantum),
                round(y / self.obstacle_quantum),
            )
            if vicino:
                # Gli ostacoli vicini restano: sono stati incontrati davvero.
                if chiave in self._obstacles:
                    continue
                self._obstacles[chiave] = (x, y)
                nuovi_vicini.append((chiave, x, y))
                if self._aggiorna_vista(x, y, margine=0.2):
                    vista_cambiata = True
            elif chiave not in self._obstacles:
                # Gli echi lontani valgono solo per la scansione corrente.
                if chiave in self._far_obstacles:
                    # Mantieni la posizione già disegnata per evitare tremolii.
                    lontani_correnti[chiave] = self._far_obstacles[chiave]
                else:
                    lontani_correnti[chiave] = (x, y)

        far_cambiato = set(lontani_correnti) != set(self._far_obstacles)
        self._far_obstacles = lontani_correnti
        self._aggiorna_etichetta_ostacoli()

        if vista_cambiata:
            self._view_dirty = True

        if self._view_dirty:
            # Il prossimo _redraw ridisegna tutto, inclusi i nuovi ostacoli.
            return

        for chiave, x, y in nuovi_vicini:
            self._disegna_ostacolo(x, y, vicino=True)
            self._obstacles_drawn.add(chiave)

        if far_cambiato:
            self.canvas.delete("obstacle_far")
            for x, y in self._far_obstacles.values():
                self._disegna_ostacolo(x, y, vicino=False)

    def on_step(self, now, x, y, yaw, track=True):
        """Registra un punto a ogni step; restituisce False se la finestra è chiusa.

        Con track=False aggiorna solo posa, timer e indicatore: usato durante
        le rotazioni, quando il robot non deve tracciare né innescare contatti.
        """
        if self.closed:
            return False
        if self._start_time is None:
            self._start_time = now
        self._elapsed = max(0.0, now - self._start_time)
        self._aggiorna_vista(x, y)
        if self._current is None:
            self._nuova_traccia(now)
        self._pose = (x, y, yaw)
        punto = (x, y)
        punti = self._current.points
        if track:
            if punti:
                precedente = punti[-1]
                if (x - precedente[0]) ** 2 + (y - precedente[1]) ** 2 > self.min_step ** 2:
                    contatto = self._incontra_disegnato(precedente, punto)
                    if contatto is not None:
                        punto_contatto, sid, trail, valido = contatto
                        if valido and not self._contact_split:
                            self._debug_contatto(
                                punto_contatto[0], punto_contatto[1], sid, trail
                            )
                            punti.append(punto)
                            self._add_segment(precedente, punto)
                            self._chiudi_traccia(now)
                            self._nuova_traccia(now)
                            self._current.points.append(punto)
                            self._contact_split = True
                        else:
                            punti.append(punto)
                            self._add_segment(precedente, punto)
                        # Resta nello stesso contatto finché il percorso non si
                        # allontana davvero da una traccia precedente.
                        self._in_contact = True
                    else:
                        punti.append(punto)
                        self._add_segment(precedente, punto)
                        self._in_contact = False
                        self._contact_split = False
            else:
                punti.append(punto)

        self._current.elapsed = max(0.0, now - self._current.start_time)
        if time.monotonic() - self._last_draw >= 0.05:
            self._redraw()
            self._last_draw = time.monotonic()
            self.root.update()
        return True

    def _ridisegna_tutto(self):
        self.canvas.delete("grid")
        self.canvas.delete("trail")
        self.canvas.delete("obstacle")
        self.canvas.delete("debug_contact")
        self._draw_grid()
        for trail in self._trails:
            trail.drawn_until = 0
        self._obstacles_drawn = set(self._obstacles)
        for x, y in self._obstacles.values():
            self._disegna_ostacolo(x, y, vicino=True)
        for x, y in self._far_obstacles.values():
            self._disegna_ostacolo(x, y, vicino=False)
        for x, y in self._debug_points:
            self._disegna_debug(x, y)

    def _redraw(self):
        if self._view_dirty:
            self._ridisegna_tutto()
            self._view_dirty = False

        for indice, trail in enumerate(self._trails, start=1):
            for i in range(max(1, trail.drawn_until), len(trail.points)):
                x0, y0 = self._to_canvas(*trail.points[i - 1])
                x1, y1 = self._to_canvas(*trail.points[i])
                self.canvas.create_line(
                    x0, y0, x1, y1, fill=trail.color, width=2, tags="trail"
                )
            trail.drawn_until = len(trail.points)
            self._aggiorna_legenda(indice, trail)

        self.canvas.tag_raise("robot")
        self.canvas.coords(self.robot_marker, *self._marker_coords(*self._pose))
        if self._current is not None:
            corrente = f" | Traccia {len(self._trails)}: {_tempo_testo(self._current.elapsed)}"
        else:
            corrente = ""
        x, y, yaw = self._pose
        self.status.config(
            text=(
                f"Tempo {_tempo_testo(self._elapsed)}{corrente}\n"
                f"x {x:.2f} m | y {y:.2f} m | θ {degrees(yaw):.0f}°"
            )
        )

    def finalizza(self):
        """Fa un ultimo disegno prima della chiusura della simulazione."""
        if not self.closed:
            self._redraw()
            self.root.update_idletasks()
            self.root.update()

    def clear(self):
        """Azzera tracce, timer, legenda, ostacoli e vista."""
        self.canvas.delete("trail")
        self.canvas.delete("obstacle")
        self.canvas.delete("debug_contact")
        self._segments.clear()
        self._grid.clear()
        for trail in self._trails:
            if trail.legend_frame is not None:
                trail.legend_frame.destroy()
        self._trails.clear()
        self._current = None
        self._in_contact = False
        self._contact_split = False
        self._obstacles.clear()
        self._far_obstacles.clear()
        self._obstacles_drawn.clear()
        self._debug_points.clear()
        self._start_time = None
        self._elapsed = 0.0
        meta = self.arena_size / 2.0
        self._view_min_x = -meta
        self._view_max_x = meta
        self._view_min_y = -meta
        self._view_max_y = meta
        self._view_dirty = True
        self._aggiorna_etichetta_ostacoli()
        self._redraw()

    def _close(self):
        self.closed = True
        self.root.withdraw()


class MovimentoRobot:
    def __init__(self, robot, node, time_step, on_step=None):
        self.cell_size = 0.5
        self.body_center_offset = 0.045  # Il centro del corpo è dietro l'asse delle ruote.
        self.seconds_per_quarter_turn = 0.6
        self.seconds_per_cell = 1.3
        self.on_step = on_step or (lambda: True)
        self.tracking = True
        self._robot = robot
        self._node = node
        self._time_step = time_step
        self._translation = node.getField("translation")
        self._rotation = node.getField("rotation")

    def posa(self):
        """Centro del corpo in metri e orientamento nel piano XY in radianti."""
        x, y, z = self._translation.getSFVec3f()
        _, _, axis_z, angle = self._rotation.getSFRotation()
        yaw = axis_z * angle
        return (
            x - self.body_center_offset * cos(yaw),
            y - self.body_center_offset * sin(yaw),
            z,
            yaw,
        )

    @property
    def centro(self):
        """Coordinate X e Y del centro del corpo, in metri."""
        x, y, _, _ = self.posa()
        return x, y

    def rotate(self, degree: float) -> bool:
        """Ruota a destra per gradi positivi e a sinistra per gradi negativi."""
        if degree == 0:
            return True
        return self._anima(
            self.posa(), 0, 0, -radians(degree),
            self.seconds_per_quarter_turn * abs(degree) / 90,
            track=False,
        )

    def ruota(self, gradi: float) -> bool:
        return self.rotate(gradi)

    def rotateto(self, direzione: str) -> bool:
        """Si orienta verso un punto cardinale del mondo con la svolta breve.
        "Nord", "Est", "Sud" e "Ovest" sono i valori validi, case-insensitive.
        """
        angoli = {"nord": 90, "est": 0, "sud": -90, "ovest": 180}
        try:
            destinazione = angoli[direzione.strip().lower()]
        except KeyError:
            raise ValueError("La direzione deve essere nord, est, sud o ovest.") from None

        yaw = self.posa()[3]
        svolta = (degrees(yaw) - destinazione) % 360
        if svolta > 180:
            svolta -= 360
        return self.rotate(svolta)

    def step(self, caselle: int) -> bool:
        """Avanza di caselle celle. Restituisce False se Webots termina."""
        if type(caselle) is not int:
            raise TypeError("Il numero di caselle deve essere intero.")
        if caselle < 0:
            raise ValueError("Il numero di caselle deve essere maggiore o uguale a zero.")
        if caselle == 0:
            return True

        posa = self.posa()
        yaw = posa[3]
        distanza = caselle * self.cell_size
        return self._anima(
            posa, distanza * cos(yaw), distanza * sin(yaw), 0,
            self.seconds_per_cell * caselle,
        )

    def _anima(self, posa, dx, dy, delta_yaw, secondi, track=True):
        x, y, z, yaw_iniziale = posa
        frames = max(1, round(secondi * 1000 / self._time_step))
        precedente_tracking = self.tracking
        self.tracking = track
        try:
            for frame in range(1, frames + 1):
                t = frame / frames
                yaw = yaw_iniziale + t * delta_yaw
                self._translation.setSFVec3f([
                    x + t * dx + self.body_center_offset * cos(yaw),
                    y + t * dy + self.body_center_offset * sin(yaw),
                    z,
                ])
                self._rotation.setSFRotation([0, 0, 1, (yaw + pi) % (2 * pi) - pi])
                self._node.resetPhysics()
                if self._robot.step(self._time_step) == -1 or self.on_step() is False:
                    return False
            return True
        finally:
            self.tracking = precedente_tracking


class CoreSensori:
    def __init__(self, robot, node, step, on_step=None, on_hits=None):
        self.cell_size = 0.5
        self.sonar_samples = 7
        self.sonar_count = 16
        self.hit_margin = 0.045  # metri: registra l'eco appena oltre la superficie rilevata
        self.obstacle_range = 3.0  # metri: raggio massimo mostrato nel tracker
        self.on_step = on_step or (lambda: True)
        self.on_hits = on_hits or (lambda hits: None)
        self.robot = robot
        self.step = step
        self.sonars = []
        self.sensor_nodes = []
        self._previous_hits = set()

        for i in range(self.sonar_count):
            sonar = robot.getDevice(f"so{i}")
            sensor_node = node.getFromProtoDef(f"SO_{i}")
            if sonar is None or sensor_node is None:
                raise ValueError(f"sonar so{i} non trovato nel PROTO.")
            sonar.enable(step)
            self.sonars.append(sonar)
            self.sensor_nodes.append(sensor_node)

    def _leggi_sonar(self):
        samples = [[] for _ in self.sonars]
        for _ in range(self.sonar_samples):
            if self.robot.step(self.step) == -1 or self.on_step() is False:
                return None
            for sonar, readings in zip(self.sonars, samples):
                readings.append(sonar.getValue())
        return [median(readings) for readings in samples]

    def aggiorna_mappa(self, cx, cy, yaw):
        """Restituisce la matrice 3x3 nel riferimento del robot, o None alla fine.

        La prima riga è davanti al robot e l'ultima dietro.
        True indica un ostacolo rilevato, False indica assenza di rilevamento.
        """
        readings = self._leggi_sonar()
        if readings is None:
            return None

        all_hits = set()
        current_hits = set()
        for sensor_node, reading in zip(self.sensor_nodes, readings):
            # La scala del sonar va da 1024 (0 m) a 0 (5 m).
            distance = 5.0 * (1.0 - reading / 1024.0)
            if distance != distance:  # lettura non valida (NaN)
                continue
            if distance < 0:
                distance = 0.0
            if distance >= self.obstacle_range:
                continue

            position = sensor_node.getPosition()
            orientation = sensor_node.getOrientation()
            hit_distance = distance + self.hit_margin
            # Le componenti X e Y dell'asse del raggio sono agli indici 0 e 3.
            hit_x = position[0] + hit_distance * orientation[0]
            hit_y = position[1] + hit_distance * orientation[3]
            vicino = distance < 2 * self.cell_size
            all_hits.add((hit_x, hit_y, vicino))
            if vicino:
                current_hits.add((hit_x, hit_y))

        self.on_hits(all_hits)

        cos_yaw = cos(yaw)
        sin_yaw = sin(yaw)

        def cella_relativa(hit_x, hit_y):
            dx = hit_x - cx
            dy = hit_y - cy
            destra = sin_yaw * dx - cos_yaw * dy
            davanti = cos_yaw * dx + sin_yaw * dy
            col = floor(destra / self.cell_size + 0.5)
            row = floor(davanti / self.cell_size + 0.5)
            return col, row

        occupied = {cella_relativa(*hit) for hit in current_hits}
        for hit in self._previous_hits:
            col, row = cella_relativa(*hit)
            if abs(col) == 1 and abs(row) == 1:
                # Mantiene per una lettura un eco precedente diventato diagonale.
                occupied.add((col, row))
        self._previous_hits = current_hits

        mappa = [[False] * 3 for _ in range(3)]
        for col, row in occupied:
            if abs(col) <= 1 and abs(row) <= 1 and (col, row) != (0, 0):
                mappa[1 - row][1 + col] = True
        return mappa


def _rileva_arena(robot, predefinita=6.0):
    """Legge la dimensione del RectangleArena marcato DEF ARENA.

    Restituisce il lato maggiore in metri; se il DEF o il campo non sono
    disponibili usa il valore predefinito (6 m per i mondi storici).
    """
    try:
        arena = robot.getFromDef("ARENA")
        if arena is not None:
            campo = arena.getField("floorSize")
            if campo is not None:
                dimensioni = campo.getSFVec2f()
                lato = max(float(dimensioni[0]), float(dimensioni[1]))
                if lato > 0:
                    print(
                        f"[TRACKER] Arena rilevata: {lato:g} x {lato:g} m",
                        flush=True,
                    )
                    return lato
    except Exception as exc:
        print(
            f"[TRACKER] Impossibile leggere DEF ARENA ({exc}); "
            f"uso {predefinita:g} m",
            flush=True,
        )
        return predefinita

    print(
        f"[TRACKER] DEF ARENA assente; uso {predefinita:g} m",
        flush=True,
    )
    return predefinita


def main():
    robot = Supervisor()
    time_step = int(robot.getBasicTimeStep())
    node = robot.getSelf()
    arena_size = _rileva_arena(robot)
    view = TrajectoryView(
        arena_size=arena_size,
        pixels_per_meter=540.0 / arena_size,
    )
    moves = MovimentoRobot(robot, node, time_step)
    sensors = CoreSensori(robot, node, time_step)

    def aggiorna_view():
        """Campiona posa e tempo simulato a ogni step senza bloccare Webots."""
        if view.closed:
            return False
        x, y, _, yaw = moves.posa()
        return view.on_step(robot.getTime(), x, y, yaw, track=moves.tracking)

    moves.on_step = sensors.on_step = aggiorna_view
    sensors.on_hits = view.add_obstacles

    door_node = robot.getFromDef("DOOR")
    door = None
    if door_node is not None:
        door = DoorController(door_node)
        keyboard = robot.getKeyboard()
        keyboard.enable(time_step)

    while robot.step(time_step) != -1 and not view.closed:
        if door is not None:
            key = keyboard.getKey()
            if key == Keyboard.UP:
                door.open_door()
            elif key == Keyboard.DOWN:
                door.close_door()

            while door.update():
                if view.closed or robot.step(time_step) == -1:
                    break

        if view.closed:
            break

        cx, cy, _, yaw = moves.posa()
        mappa = sensors.aggiorna_mappa(cx, cy, yaw)
        if mappa is None or view.closed:
            break
        print("Mappa 3x3 relativa al robot:", flush=True)
        for riga in mappa:
            print(riga, flush=True)

        x1 = mappa[0][1]
        x2 = mappa[2][0]

        if x1:
            moves.rotate(90)
        elif x2 and not mappa[1][0]:
            moves.rotate(-90)

        if view.closed:
            break

        if not mappa[0][1]:
            moves.step(1)  # Avanza di una casella in avanti

    view.finalizza()
    view.root.destroy()


if __name__ == "__main__":
    main()
