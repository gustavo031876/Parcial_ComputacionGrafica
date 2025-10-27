# ===================================================================
# Brazo Robótico 3D  - AGARRE 

# ===================================================================
# INSTRUCCIONES SIMPLES:
#   1. Presiona T para ver el radio de agarre (esfera verde)
#   2. Acerca la pinza a un cubo (con W/S/I/K)
#   3. Presiona O para cerrar y mantén presionado
#   4. Cuando esté cerca, se agarra AUTOMÁTICAMENTE
#   5. Mueve el brazo (el cubo va contigo)
#   6. Presiona U para soltar
# ===================================================================

from OpenGL.GL import *
from OpenGL.GLU import *
from OpenGL.GLUT import *
import math, sys, time, random

# ==========================================
# CONFIGURACIÓN
# ==========================================
TOTAL_GRIP_DROP = 0.3
FLOOR_HEIGHT = 0.0
MESH_LIMIT = 10.0

ARM_CONFIG = {
    "base_height": 1.2,
    "arm_length": 2.5,
    "forearm_length": 2.0,
    "wrist_length": 0.8,
    "shoulder_limits": (-45.0, 90.0),
    "elbow_limits": (-60.0, 100.0),
    "grip_limits": (7.2, 40.0),
    "rotation_speed": 45.0,
    "grip_speed": 35.0,
    "base_move_speed": 2.0,
    "floor_offset": 0.0
}

OBJECT_CONFIG = {
    "cube_size": 0.4,
    "pickup_distance": 0.60,      #  60cm 
    "grip_close_angle": 8.0,      #  Permite cerrar más
    "base_collision_radius": 1.0,
    "finger_pivot_x": 0.25,
    "finger_tip_length": 0.4,
    "finger_touch_epsilon": 0.015  #  Más permisivo
}

DEBUG_MODE = True  # Activado por defecto

def clamp(v, a, b):
    return max(a, min(b, v))

# ==========================================
# CLASE WORLDOBJECT
# ==========================================
class WorldObject:
    def __init__(self, x, z, size=0.4):
        self.initial_pos = {'x': float(x), 'z': float(z)} # Para reinicio
        self.x = float(x)
        self.z = float(z)
        self.size = float(size)
        self.y = max(FLOOR_HEIGHT + (self.size / 2.0), self.size / 2.0)
        self.is_grabbed = False
        self.color = (random.uniform(0.45, 0.95),
                      random.uniform(0.35, 0.85),
                      random.uniform(0.2, 0.7))

    def draw(self):
        glPushMatrix()
        if self.is_grabbed:
            glMaterialfv(GL_FRONT, GL_AMBIENT_AND_DIFFUSE, (1.0, 1.0, 0.0, 1.0))  # Amarillo
        else:
            glMaterialfv(GL_FRONT, GL_AMBIENT_AND_DIFFUSE, (self.color[0], self.color[1], self.color[2], 1.0))
        glTranslatef(self.x, self.y, self.z)
        glutSolidCube(self.size)
        glPopMatrix()

    def distance_to_3d(self, x, y, z):
        """Distancia 3D completa"""
        return math.sqrt((self.x - x)**2 + (self.y - y)**2 + (self.z - z)**2)

# ==========================================
# CLASE CAMARA
# ==========================================
class Camera:
    def __init__(self, pos=(0, 3, 12), target=(0, 2, 0), zoom=1.0):
        self.pos = list(pos)
        self.target = list(target)
        self.zoom = zoom
        self.rot_x = 25.0
        self.rot_y = -40.0
        self.mouse_down = False
        self.mouse_pos = [0, 0]

    def apply_transform(self):
        glLoadIdentity()
        gluLookAt(self.pos[0], self.pos[1], self.pos[2],
                  self.target[0], self.target[1], self.target[2],
                  0, 1, 0)
        glScalef(self.zoom, self.zoom, self.zoom)
        glRotatef(self.rot_x, 1, 0, 0)
        glRotatef(self.rot_y, 0, 1, 0)

    def handle_mouse(self, button, state, x, y):
        if button == GLUT_LEFT_BUTTON:
            self.mouse_down = (state == GLUT_DOWN)
            self.mouse_pos = [x, y]
        elif state == GLUT_DOWN:
            if button == 3: self.zoom *= 1.05
            if button == 4: self.zoom /= 1.05

    def handle_motion(self, x, y):
        if self.mouse_down:
            dx = x - self.mouse_pos[0]
            dy = y - self.mouse_pos[1]
            self.rot_y += dx * 0.4
            self.rot_x += dy * 0.4
            self.mouse_pos = [x, y]

# ==========================================
# CLASE ROBOTICARM 
# ==========================================
class RoboticArm:
    def __init__(self, config):
        self.initial_state = {
            'base_pos': {'x': 0.0, 'z': 0.0},
            'angles': {
                'base': 0.0, 'shoulder': 40.0, 'elbow': 0.0,
                'wrist': 0.0, 'grip': 25.0
            }
        }
        self.config = config
        self.grabbed_object = None # Inicializar antes de llamar a reset
        self.reset() # Inicializa el estado

    def reset(self):
        """Reinicia el brazo a su estado inicial."""
        self.base_pos = self.initial_state['base_pos'].copy()
        self.target_base_pos = self.initial_state['base_pos'].copy()
        self.current_angles = self.initial_state['angles'].copy()
        self.target_angles = self.initial_state['angles'].copy()
        self.grip_state = 'idle'
        if self.grabbed_object:
            self.grabbed_object.is_grabbed = False
        self.grabbed_object = None
        self.closest_distance = 999.0  #  Para debug
        print("\n[REINICIO] Brazo robótico reseteado a su posición inicial.")

    def set_target_angle(self, joint, value):
        if joint in ('shoulder', 'elbow'):
            min_val, max_val = self.config[f"{joint}_limits"]
            self.target_angles[joint] = clamp(value, min_val, max_val)
        else:
            self.target_angles[joint] = value

    def move_base(self, dx, dz, world_objects):
        """Colisión de base"""
        new_x = clamp(self.target_base_pos['x'] + dx, -MESH_LIMIT, MESH_LIMIT)
        new_z = clamp(self.target_base_pos['z'] + dz, -MESH_LIMIT, MESH_LIMIT)
        collision_radius = OBJECT_CONFIG['base_collision_radius']

        for obj in world_objects:
            if not obj.is_grabbed:
                effective_radius = collision_radius + (obj.size / 2.0)
                distance = math.hypot(obj.x - new_x, obj.z - new_z)
                if distance < effective_radius:
                    print(f"[COLISIÓN] Base bloqueada")
                    return False

        self.target_base_pos['x'] = new_x
        self.target_base_pos['z'] = new_z
        return True

    def update(self, dt, world_objects):
        """ Update con agarre """
        # Actualizar posición base
        for axis in ('x', 'z'):
            diff = self.target_base_pos[axis] - self.base_pos[axis]
            change = diff * self.config['base_move_speed'] * dt
            self.base_pos[axis] += (change if abs(change) < abs(diff) else diff)

        # Actualizar ángulos
        for joint in ('base', 'shoulder', 'elbow', 'wrist'):
            diff = self.target_angles[joint] - self.current_angles[joint]
            if joint in ('base', 'wrist'):
                if diff > 180: diff -= 360
                if diff < -180: diff += 360
            change = diff * self.config['rotation_speed'] * dt * 0.1
            self.current_angles[joint] += (change if abs(change) < abs(diff) else diff)

        grip_speed = self.config['grip_speed'] * dt
        min_g, max_g = self.config['grip_limits']

        if self.grip_state == 'opening':
            # Abrir la pinza correctamente
            proposed = self.current_angles['grip'] + grip_speed
            self.current_angles['grip'] = min(max_g, proposed)
            # Si la pinza se abre completamente, soltar objeto
            if self.grabbed_object is not None and self.current_angles['grip'] > 25.0:
                self.release_object()

        elif self.grip_state == 'closing':
            # Cerrar la pinza
            proposed = self.current_angles['grip'] - grip_speed
            proposed = max(proposed, OBJECT_CONFIG['grip_close_angle'])
            
            sep = self._estimate_finger_tip_separation(proposed)

            # Detener cuando los dedos se tocan
            if sep <= OBJECT_CONFIG['finger_touch_epsilon']:
                self.current_angles['grip'] = max(proposed, OBJECT_CONFIG['grip_close_angle'])
                self.grip_state = 'idle'
            else:
                self.current_angles['grip'] = proposed

        #  Intentar agarrar SIEMPRE que la pinza esté cerrada (no solo "closing")
        # Esto es la clave: no importa el estado, si la pinza está cerrada y hay algo cerca, AGARRA
        if self.grabbed_object is None and self.current_angles['grip'] < 20.0:
            # Si la pinza está relativamente cerrada (menos de 20°), intentar agarrar
            self._try_grab_object(world_objects)

        #  Actualizar posición del objeto agarrado
        if self.grabbed_object is not None:
            tip = self.get_tip_position()
            self.grabbed_object.x = tip['x']
            self.grabbed_object.z = tip['z']
            self.grabbed_object.y = tip['y'] - (self.grabbed_object.size / 2.0) + 0.08

        #  Calcular distancia al objeto más cercano (para debug)
        self._update_closest_distance(world_objects)

    def _update_closest_distance(self, world_objects):
        """Calcula distancia al objeto más cercano"""
        tip = self.get_tip_position()
        self.closest_distance = 999.0
        for obj in world_objects:
            if not obj.is_grabbed:
                dist = obj.distance_to_3d(tip['x'], tip['y'], tip['z'])
                if dist < self.closest_distance:
                    self.closest_distance = dist

    def _try_grab_object(self, world_objects):
        """ Lógica de agarre """
        tip = self.get_tip_position()
        pickup_dist = OBJECT_CONFIG['pickup_distance']

        for obj in world_objects:
            if obj.is_grabbed:
                continue
            
            # Calcular distancia 3D
            distance = obj.distance_to_3d(tip['x'], tip['y'], tip['z'])
            
            #  ÚNICA CONDICIÓN: distancia
            if distance <= pickup_dist:
                obj.is_grabbed = True
                self.grabbed_object = obj
                # Alinear inmediatamente
                obj.x = tip['x']
                obj.z = tip['z']
                obj.y = tip['y'] - (obj.size / 2.0) + 0.08
                print(f"\n{'='*60}")
                print(f"✅✅✅ ¡AGARRE EXITOSO! ✅✅✅")
                print(f"Objeto agarrado en posición ({obj.x:.2f}, {obj.z:.2f})")
                print(f"Distancia al agarrar: {distance:.3f}m")
                print(f"{'='*60}\n")
                return True

        return False

    def release_object(self):
        """Soltar objeto"""
        if self.grabbed_object is not None:
            obj = self.grabbed_object
            obj.y = max(FLOOR_HEIGHT + (obj.size / 2.0), obj.size / 2.0)
            obj.is_grabbed = False
            print(f"\n{'='*60}")
            print(f"📦 OBJETO SOLTADO")
            print(f"Posición final: ({obj.x:.2f}, {obj.z:.2f})")
            print(f"{'='*60}\n")
            self.grabbed_object = None

    def get_tip_position(self):
        """Calcula posición 3D de la punta"""
        base_rad = math.radians(self.current_angles['base'])
        shoulder_rad = math.radians(self.current_angles['shoulder'])
        elbow_rad = math.radians(self.current_angles['elbow'])
        total_angle = shoulder_rad + elbow_rad

        y_pivot = self.config['base_height'] + 0.5

        y_tip = y_pivot + \
                self.config['arm_length'] * math.cos(shoulder_rad) + \
                self.config['forearm_length'] * math.cos(total_angle) + \
                self.config['wrist_length'] * math.cos(total_angle) - \
                TOTAL_GRIP_DROP * math.cos(total_angle)

        horiz = self.config['arm_length'] * math.sin(shoulder_rad) + \
                self.config['forearm_length'] * math.sin(total_angle) + \
                self.config['wrist_length'] * math.sin(total_angle) - \
                TOTAL_GRIP_DROP * math.sin(total_angle)

        x_tip = self.base_pos['x'] + horiz * math.sin(base_rad)
        z_tip = self.base_pos['z'] + horiz * math.cos(base_rad)

        return {'x': x_tip, 'y': y_tip, 'z': z_tip}

    def get_tip_y(self, shoulder_angle, elbow_angle):
        """Calcula altura de la punta"""
        shoulder_rad = math.radians(shoulder_angle)
        elbow_rad = math.radians(elbow_angle)
        y_pivot = self.config['base_height'] + 0.5
        total_angle_rad = shoulder_rad + elbow_rad
        y_projection = self.config['arm_length'] * math.cos(shoulder_rad) + \
                       self.config['forearm_length'] * math.cos(total_angle_rad) + \
                       self.config['wrist_length'] * math.cos(total_angle_rad) - \
                       TOTAL_GRIP_DROP * math.cos(total_angle_rad)
        return y_pivot + y_projection

    def _estimate_finger_tip_separation(self, grip_angle_deg):
        """Calcula separación entre dedos"""
        rad = math.radians(grip_angle_deg)
        pivot = OBJECT_CONFIG['finger_pivot_x']
        lateral = pivot * math.cos(rad) + 0.05
        return max(0.0, 2.0 * lateral)

    def draw(self):
        """Dibuja el brazo completo"""
        glPushMatrix()
        glTranslatef(self.base_pos['x'], 0.0, self.base_pos['z'])
        self._draw_base_and_support()
        glTranslatef(0.0, self.config['base_height'] + 0.5, 0.0)
        glRotatef(self.current_angles['base'], 0.0, 1.0, 0.0)
        self._draw_joint(0.28)
        glRotatef(self.current_angles['shoulder'], 1.0, 0.0, 0.0)
        self._draw_segment(self.config['arm_length'], 0.22)
        glTranslatef(0.0, self.config['arm_length'], 0.0)
        self._draw_joint(0.22)
        glRotatef(self.current_angles['elbow'], 1.0, 0.0, 0.0)
        self._draw_segment(self.config['forearm_length'], 0.18)
        glTranslatef(0.0, self.config['forearm_length'], 0.0)
        self._draw_joint(0.18)
        glRotatef(self.current_angles['wrist'], 0.0, 1.0, 0.0)
        self._draw_segment(self.config['wrist_length'], 0.15)
        glTranslatef(0.0, self.config['wrist_length'], 0.0)
        self._draw_joint(0.12)
        self._draw_gripper(self.current_angles['grip'])
        glPopMatrix()

        # Indicadores DEBUG
        if DEBUG_MODE: self._draw_debug_indicators()

    def _draw_debug_indicators(self):
        """Dibuja los indicadores de depuración"""
        tip = self.get_tip_position()
        
        # Esfera roja en la punta
        glPushMatrix()
        glDisable(GL_LIGHTING)
        glColor3f(1.0, 0.0, 0.0)
        glTranslatef(tip['x'], tip['y'], tip['z'])
        glutWireSphere(0.08, 12, 12)
        glEnable(GL_LIGHTING)
        glPopMatrix()
        
        # Esfera verde (radio de agarre) - GRANDE
        glPushMatrix()
        glDisable(GL_LIGHTING)
        if self.closest_distance <= OBJECT_CONFIG['pickup_distance']:
            glColor3f(0.0, 1.0, 0.0)  # Verde brillante si hay algo cerca
        else:
            glColor3f(0.0, 0.5, 0.0)  # Verde oscuro si no
        glTranslatef(tip['x'], tip['y'], tip['z'])
        glutWireSphere(OBJECT_CONFIG['pickup_distance'], 24, 24)
        glEnable(GL_LIGHTING)
        glPopMatrix()
        
        # Círculo de colisión de base
        glPushMatrix()
        glDisable(GL_LIGHTING)
        glColor3f(0.0, 0.5, 1.0)
        glTranslatef(self.base_pos['x'], 0.02, self.base_pos['z'])
        glBegin(GL_LINE_LOOP)
        for i in range(36):
            angle = 2.0 * math.pi * i / 36
            radius = OBJECT_CONFIG['base_collision_radius']
            x = radius * math.cos(angle)
            z = radius * math.sin(angle)
            glVertex3f(x, 0, z)
        glEnd()
        glEnable(GL_LIGHTING)
        glPopMatrix()

    def _draw_base_and_support(self):
        glPushMatrix()
        glMaterialfv(GL_FRONT, GL_AMBIENT_AND_DIFFUSE, (0.4, 0.4, 0.45, 1.0))
        glTranslatef(0.0, self.config['base_height'] / 2.0, 0.0)
        glPushMatrix()
        glScalef(3.0, self.config['base_height'], 3.0)
        glutSolidSphere(0.5, 32, 32)
        glPopMatrix()
        glPopMatrix()

        glPushMatrix()
        glMaterialfv(GL_FRONT, GL_AMBIENT_AND_DIFFUSE, (0.6, 0.6, 0.65, 1.0))
        glTranslatef(0.0, self.config['base_height'] + 0.0, 0.0)
        glRotatef(-90, 1, 0, 0)
        glutSolidCylinder(0.35, 0.5, 24, 1)
        glPopMatrix()

    def _draw_joint(self, radius):
        glMaterialfv(GL_FRONT, GL_AMBIENT_AND_DIFFUSE, (0.85, 0.85, 0.9, 1.0))
        glutSolidSphere(radius, 28, 28)

    def _draw_segment(self, length, radius):
        glPushMatrix()
        glMaterialfv(GL_FRONT, GL_AMBIENT_AND_DIFFUSE, (0.75, 0.75, 0.8, 1.0))
        glRotatef(-90, 1, 0, 0)
        glutSolidCylinder(radius, length, 24, 1)
        glPopMatrix()

    def _draw_gripper(self, angle_deg):
        glPushMatrix()
        glMaterialfv(GL_FRONT, GL_AMBIENT_AND_DIFFUSE, (0.55, 0.55, 0.6, 1.0))
        glPushMatrix()
        glScalef(0.3, 0.1, 0.3)
        glutSolidCube(1.0)
        glPopMatrix()
        self._draw_finger('left', angle_deg)
        self._draw_finger('right', angle_deg)
        glPopMatrix()

    def _draw_finger(self, side, angle):
        direction = 1 if side == 'right' else -1
        glPushMatrix()
        glRotatef(direction * angle, 0.0, 0.0, 1.0)
        glTranslatef(direction * 0.25, 0.15, 0.0)
        glMaterialfv(GL_FRONT, GL_AMBIENT_AND_DIFFUSE, (0.55, 0.55, 0.6, 1.0))
        glPushMatrix()
        glScalef(0.1, 0.4, 0.15)
        glutSolidCube(1.0)
        glPopMatrix()
        glPushMatrix()
        glTranslatef(direction * 0.05, 0.25, 0.0)
        glRotatef(direction * 40, 0.0, 0.0, 1.0)
        glScalef(0.1, 0.25, 0.15)
        glutSolidCube(1.0)
        glPopMatrix()
        glPopMatrix()

# ==========================================
# FUNCIONES GLUT
# ==========================================
last_time = time.time()
camera = Camera()
robot_arm = RoboticArm(ARM_CONFIG)
world_objects = []

def init_gl():
    glEnable(GL_BLEND)
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA)
    glEnable(GL_LINE_SMOOTH)
    glHint(GL_LINE_SMOOTH_HINT, GL_NICEST)
    glClearColor(0.1, 0.1, 0.12, 1.0)
    glEnable(GL_DEPTH_TEST)
    glEnable(GL_LIGHTING)
    glEnable(GL_LIGHT0)
    glEnable(GL_NORMALIZE)
    glShadeModel(GL_SMOOTH)
    glLightfv(GL_LIGHT0, GL_POSITION, [6.0, 10.0, 12.0, 1.0])
    glLightfv(GL_LIGHT0, GL_AMBIENT, [0.25, 0.25, 0.25, 1.0])
    glLightfv(GL_LIGHT0, GL_DIFFUSE, [0.95, 0.95, 0.95, 1.0])
    glMaterialfv(GL_FRONT, GL_SPECULAR, [1.0, 1.0, 1.0, 1.0])
    glMaterialf(GL_FRONT, GL_SHININESS, 48.0)

def draw_ground():
    glPushMatrix()
    glMaterialfv(GL_FRONT, GL_AMBIENT_AND_DIFFUSE, [0.28, 0.5, 0.28, 1.0])
    glBegin(GL_LINES)
    for i in range(int(-MESH_LIMIT), int(MESH_LIMIT)+1):
        glVertex3f(i, FLOOR_HEIGHT, -MESH_LIMIT)
        glVertex3f(i, FLOOR_HEIGHT, MESH_LIMIT)
        glVertex3f(-MESH_LIMIT, FLOOR_HEIGHT, i)
        glVertex3f(MESH_LIMIT, FLOOR_HEIGHT, i)
    glEnd()
    glPopMatrix()

def display():
    global last_time
    now = time.time()
    dt = now - last_time
    last_time = now
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT)
    camera.apply_transform()
    robot_arm.update(dt, world_objects)
    draw_ground()
    for obj in world_objects:
        obj.draw()
    robot_arm.draw()
    
    if int(now * 10) % 60 == 0 and DEBUG_MODE:
        # --- Interfaz de texto mejorada ---
        tip = robot_arm.get_tip_position()
        tip_pos_str = f"Punta: ({tip['x']:.2f}, {tip['y']:.2f}, {tip['z']:.2f})"

        grip_status = "Sujetando"
        if not robot_arm.grabbed_object:
            if robot_arm.current_angles['grip'] > 20.0:
                grip_status = "Abierta"
            else:
                grip_status = "Cerrada"
        
        grip_str = f"Pinza: {grip_status} ({robot_arm.current_angles['grip']:.1f}°)"

        print(f"{tip_pos_str} | {grip_str}", end='\r')
    
    glutSwapBuffers()

def reshape(w, h):
    if h == 0: h = 1
    glViewport(0, 0, w, h)
    glMatrixMode(GL_PROJECTION)
    glLoadIdentity()
    gluPerspective(45.0, float(w) / h, 0.1, 100.0)
    glMatrixMode(GL_MODELVIEW)

def reset_scene():
    """Reinicia la escena completa: brazo y objetos."""
    robot_arm.reset()
    for obj in world_objects:
        obj.x = obj.initial_pos['x']
        obj.z = obj.initial_pos['z']
        obj.y = max(FLOOR_HEIGHT + (obj.size / 2.0), obj.size / 2.0)
        obj.is_grabbed = False
    print("[REINICIO] Posición de todos los objetos restaurada.")

def keyboard(key, x, y):
    global DEBUG_MODE
    key_str = key.decode("utf-8").lower()
    step = 10.0
    
    if key_str in ('q', chr(27)):
        sys.exit(0)
    elif key_str == 'w':
        robot_arm.set_target_angle('shoulder', robot_arm.target_angles['shoulder'] + step)
    elif key_str == 'i':
        robot_arm.set_target_angle('elbow', robot_arm.target_angles['elbow'] + step)
    
    floor_limit = FLOOR_HEIGHT + 0.05
    if key_str == 's':
        proposed_shoulder = robot_arm.target_angles['shoulder'] - step
        if robot_arm.get_tip_y(proposed_shoulder, robot_arm.target_angles['elbow']) >= floor_limit:
            robot_arm.set_target_angle('shoulder', proposed_shoulder)
    elif key_str == 'k':
        proposed_elbow = robot_arm.target_angles['elbow'] - step
        if robot_arm.get_tip_y(robot_arm.target_angles['shoulder'], proposed_elbow) >= floor_limit:
            robot_arm.set_target_angle('elbow', proposed_elbow)
    
    elif key_str == 'a':
        robot_arm.set_target_angle('base', robot_arm.target_angles['base'] - step)
    elif key_str == 'd':
        robot_arm.set_target_angle('base', robot_arm.target_angles['base'] + step)
    elif key_str == 'j':
        robot_arm.set_target_angle('wrist', robot_arm.target_angles['wrist'] - step)
    elif key_str == 'l':
        robot_arm.set_target_angle('wrist', robot_arm.target_angles['wrist'] + step)
    elif key_str == 'u':
        robot_arm.grip_state = 'opening'
    elif key_str == 'o':
        robot_arm.grip_state = 'closing'
    elif key_str == 'z':
        camera.zoom *= 1.1
    elif key_str == 'x':
        camera.zoom /= 1.1
    elif key_str == 'r':
        reset_scene()
    elif key_str == 't':
        DEBUG_MODE = not DEBUG_MODE
        print(f"\n[🔧 DEBUG] Modo {'ACTIVADO ✅' if DEBUG_MODE else 'DESACTIVADO ❌'}\n")

def keyboard_up(key, x, y):
    if key.decode("utf-8").lower() in ('u', 'o'):
        robot_arm.grip_state = 'idle'

def special_keys(key, x, y):
    move_step = 0.5
    if key == GLUT_KEY_UP:
        robot_arm.move_base(0, -move_step, world_objects)
    elif key == GLUT_KEY_DOWN:
        robot_arm.move_base(0, move_step, world_objects)
    elif key == GLUT_KEY_LEFT:
        robot_arm.move_base(-move_step, 0, world_objects)
    elif key == GLUT_KEY_RIGHT:
        robot_arm.move_base(move_step, 0, world_objects)

def idle():
    glutPostRedisplay()

def main():
    glutInit(sys.argv)
    glutInitDisplayMode(GLUT_DOUBLE | GLUT_RGB | GLUT_DEPTH)
    glutInitWindowSize(1280, 800)
    glutCreateWindow(b"Brazo Robotico - Gustavo Tapias")
    init_gl()

    # Crear 3 cubos iniciales en posiciones accesibles
    world_objects.append(WorldObject(3.0, 2.0, OBJECT_CONFIG['cube_size']))
    world_objects.append(WorldObject(-2.0, 4.0, OBJECT_CONFIG['cube_size']))
    world_objects.append(WorldObject(0.0, 6.0, OBJECT_CONFIG['cube_size']))

    glutDisplayFunc(display)
    glutReshapeFunc(reshape)
    glutKeyboardFunc(keyboard)
    glutKeyboardUpFunc(keyboard_up)
    glutSpecialFunc(special_keys)
    glutMouseFunc(camera.handle_mouse)
    glutMotionFunc(camera.handle_motion)
    glutIdleFunc(idle)

    print("""
╔═══════════════════════════════════════════════════════════════════╗
║  BRAZO ROBÓTICO 3D                ║
╚═══════════════════════════════════════════════════════════════════╝

""")
    glutMainLoop()

if __name__ == '__main__':
    main()