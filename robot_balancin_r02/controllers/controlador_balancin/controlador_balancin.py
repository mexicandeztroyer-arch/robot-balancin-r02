import math
import csv
from controller import Robot, Keyboard

# ==============================================================================
# CONFIGURACION GENERAL (Basada en Practica 4 - Robot R02 UNITEC)
# ==============================================================================
TIME_STEP = 10          # 10 ms -> 100 Hz nominales de control
TELEMETRIA_MS = 200     # 200 ms -> 5 Hz de registro CSV (igual que la guia)

# Parametros iniciales del PID (valores didacticos de referencia)
Kp = 16.0
Ki = 0.0
Kd = 0.4
trim_deg = 0.0          # Consigna base en grados (-4 a +4)

# Limites operativos y de seguridad (Anexo D y pagina 7)
PWM_MAX = 255.0
MAX_VEL_RAD_S = 18.0    # Velocidad maxima equivalente de los motorreductores TT
ANGULO_CAIDA_DEG = 30.0 # Corte automatico por inclinacion >= 30 grados
CADUCIDAD_MOVE_MS = 600 # Un MOVE aislado caduca a los 600 ms
TIMEOUT_ENLACE_MS = 12000 # Sin PING ni MOVE por 12 s corta motores

# ==============================================================================
# INICIALIZACION DE WEBOTS Y DISPOSITIVOS
# ==============================================================================
robot = Robot()
keyboard = robot.getKeyboard()
keyboard.enable(TIME_STEP)

imu = robot.getDevice("imu")
imu.enable(TIME_STEP)

gyro = robot.getDevice("gyro")
gyro.enable(TIME_STEP)

motor_izq = robot.getDevice("motor_izq")
motor_der = robot.getDevice("motor_der")
motor_izq.setPosition(float('inf'))
motor_der.setPosition(float('inf'))
motor_izq.setVelocity(0.0)
motor_der.setVelocity(0.0)

# ==============================================================================
# VARIABLES DE ESTADO Y CONTROL
# ==============================================================================
estado = "DESARMADO"    # DESARMADO, LISTO, ACTIVO, CAIDA, ENLACE
calibrado = False
offset_pitch_deg = 0.0

integral_error = 0.0
cmd_avance_deg = 0.0    # Inclinacion comandada (-3 a +3 deg)
cmd_giro_pwm = 0.0      # Diferencial de giro (-55 a +55 PWM)

ultimo_move_ms = 0
ultimo_enlace_ms = 0
ultimo_log_ms = 0
ultimo_tecla_ms = 0

# Registro en memoria para exportar CSV compatible con Hojas B, C y D
registros_csv = []

def limitar(valor, minimo, maximo):
    return max(minimo, min(maximo, valor))

def aplicar_pwm(pwm_l, pwm_r):
    """Convierte cuentas PWM [-255, 255] a velocidad angular en Webots."""
    pwm_l = limitar(pwm_l, -PWM_MAX, PWM_MAX)
    pwm_r = limitar(pwm_r, -PWM_MAX, PWM_MAX)
    vel_l = (pwm_l / PWM_MAX) * MAX_VEL_RAD_S
    vel_r = (pwm_r / PWM_MAX) * MAX_VEL_RAD_S
    motor_izq.setVelocity(vel_l)
    motor_der.setVelocity(vel_r)
    return int(round(pwm_l)), int(round(pwm_r))

def guardar_csv(nombre_archivo="telemetria_balancin.csv"):
    cabecera = ["ms", "estado", "ref_deg", "ang_deg", "error_deg", "gyro_dps", "pwm_izq", "pwm_der"]
    try:
        with open(nombre_archivo, mode="w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(cabecera)
            writer.writerows(registros_csv)
        print(f"[CSV] Guardado exitoso: {nombre_archivo} ({len(registros_csv)} muestras)")
    except Exception as e:
        print(f"[CSV] No se pudo escribir archivo local (normal en webots.cloud): {e}")

def imprimir_ayuda():
    print("\n" + "="*65)
    print(" CONTROLADOR ROBOT BALANCIN R02 (WEBOTS - 100 Hz)")
    print(" Haz clic en la ventana 3D de Webots y usa las siguientes teclas:")
    print("  [C] -> CAL   : Calibrar cero vertical (LISTO)")
    print("  [A] -> ARM   : Armar PID (requiere estar calibrado y cerca de 0 deg)")
    print("  [S] -> STOP  : Paro inmediato y desarmado (PWM 0/0)")
    print("  [P] -> PING  : Renovar latido de enlace (evita corte a los 12 s)")
    print("  [Flecha Arriba / Abajo]   : MOVE avance/retroceso (+1.5 / -1.5 deg)")
    print("  [Flecha Izq / Der]        : MOVE giro izq/der (-25 / +25 PWM)")
    print("  [1 / 2] -> Bajar / Subir Kp (-1.0 / +1.0)")
    print("  [3 / 4] -> Bajar / Subir Kd (-0.1 / +0.1)")
    print("  [5 / 6] -> Bajar / Subir Ki (-0.2 / +0.2)")
    print("  [T]     -> Imprimir STATUS actual en consola")
    print("  [G]     -> Guardar archivo telemetria_balancin.csv")
    print("="*65 + "\n")

imprimir_ayuda()

# ==============================================================================
# BUCLE PRINCIPAL DE SIMULACION (100 Hz)
# ==============================================================================
dt = TIME_STEP / 1000.0

while robot.step(TIME_STEP) != -1:
    ahora_ms = int(round(robot.getTime() * 1000))

    # 1. Lectura de sensores (InertialUnit -> Pitch en Y; Gyro -> Vel angular en Y)
    rpy = imu.getRollPitchYaw()
    ang_crudo_deg = math.degrees(rpy[1])  # Rotacion alrededor de +Y (positivo = cae al frente)
    ang_deg = ang_crudo_deg - offset_pitch_deg

    vel_ang_rad = gyro.getValues()[1]     # Velocidad angular alrededor de +Y
    gyro_dps = math.degrees(vel_ang_rad)

    # 2. Lectura de comandos por teclado (con antirrebote de 150 ms para comandos discretos)
    key = keyboard.getKey()
    while key != -1:
        # Comandos continuos de movimiento (renuevan caducidad de 600 ms y enlace de 12 s)
        if key == Keyboard.UP:
            cmd_avance_deg = 1.5
            ultimo_move_ms = ahora_ms
            ultimo_enlace_ms = ahora_ms
        elif key == Keyboard.DOWN:
            cmd_avance_deg = -1.5
            ultimo_move_ms = ahora_ms
            ultimo_enlace_ms = ahora_ms
        elif key == Keyboard.LEFT:
            cmd_giro_pwm = -25.0
            ultimo_move_ms = ahora_ms
            ultimo_enlace_ms = ahora_ms
        elif key == Keyboard.RIGHT:
            cmd_giro_pwm = 25.0
            ultimo_move_ms = ahora_ms
            ultimo_enlace_ms = ahora_ms

        # Comandos discretos (con antirrebote)
        elif (ahora_ms - ultimo_tecla_ms) > 180:
            ultimo_tecla_ms = ahora_ms
            if key == ord('C'):
                if estado != "ACTIVO":
                    if abs(gyro_dps) <= 5.0:
                        offset_pitch_deg = ang_crudo_deg
                        ang_deg = 0.0
                        calibrado = True
                        estado = "LISTO"
                        print(f"[{ahora_ms} ms] CAL -> LISTO (offset={offset_pitch_deg:.2f} deg)")
                    else:
                        print(f"[{ahora_ms} ms] CAL_MOV -> Manten el robot inmovil")
            elif key == ord('A'):
                ultimo_enlace_ms = ahora_ms
                if calibrado and abs(ang_deg - trim_deg) <= 5.0 and abs(gyro_dps) <= 10.0:
                    integral_error = 0.0
                    estado = "ACTIVO"
                    print(f"[{ahora_ms} ms] ARM -> ACTIVO (Kp={Kp}, Ki={Ki}, Kd={Kd})")
                else:
                    print(f"[{ahora_ms} ms] ARM rechazado (calibrado={calibrado}, ang={ang_deg:.1f} deg)")
            elif key == ord('S'):
                estado = "DESARMADO"
                integral_error = 0.0
                cmd_avance_deg = 0.0
                cmd_giro_pwm = 0.0
                aplicar_pwm(0, 0)
                print(f"[{ahora_ms} ms] STOP -> DESARMADO (PWM 0/0)")
            elif key == ord('P'):
                ultimo_enlace_ms = ahora_ms
                print(f"[{ahora_ms} ms] PING recibido -> Enlace renovado")
            elif key == ord('1') and estado != "ACTIVO":
                Kp = max(0.0, round(Kp - 1.0, 2))
                print(f"PID actualizado -> Kp={Kp}, Ki={Ki}, Kd={Kd}")
            elif key == ord('2') and estado != "ACTIVO":
                Kp = min(100.0, round(Kp + 1.0, 2))
                print(f"PID actualizado -> Kp={Kp}, Ki={Ki}, Kd={Kd}")
            elif key == ord('3') and estado != "ACTIVO":
                Kd = max(0.0, round(Kd - 0.1, 2))
                print(f"PID actualizado -> Kp={Kp}, Ki={Ki}, Kd={Kd}")
            elif key == ord('4') and estado != "ACTIVO":
                Kd = min(10.0, round(Kd + 0.1, 2))
                print(f"PID actualizado -> Kp={Kp}, Ki={Ki}, Kd={Kd}")
            elif key == ord('5') and estado != "ACTIVO":
                Ki = max(0.0, round(Ki - 0.2, 2))
                print(f"PID actualizado -> Kp={Kp}, Ki={Ki}, Kd={Kd}")
            elif key == ord('6') and estado != "ACTIVO":
                Ki = min(40.0, round(Ki + 0.2, 2))
                print(f"PID actualizado -> Kp={Kp}, Ki={Ki}, Kd={Kd}")
            elif key == ord('T'):
                print(f"STATUS | ms={ahora_ms} | estado={estado} | ref={trim_deg+cmd_avance_deg:.2f} | ang={ang_deg:.2f} | gyro={gyro_dps:.1f}")
            elif key == ord('G'):
                guardar_csv()

        key = keyboard.getKey()

    # 3. Caducidad de comando MOVE (600 ms) y Watchdog de Enlace (12 s)
    if (ahora_ms - ultimo_move_ms) > CADUCIDAD_MOVE_MS:
        cmd_avance_deg = 0.0
        cmd_giro_pwm = 0.0

    if estado == "ACTIVO" and (ahora_ms - ultimo_enlace_ms) > TIMEOUT_ENLACE_MS:
        estado = "ENLACE"
        integral_error = 0.0
        aplicar_pwm(0, 0)
        print(f"[{ahora_ms} ms] ENLACE -> Corte por inactividad (>12 s sin PING/MOVE)")

    # 4. Corte de seguridad por inclinacion excesiva (>= 30 grados)
    if estado == "ACTIVO" and abs(ang_deg) >= ANGULO_CAIDA_DEG:
        estado = "CAIDA"
        integral_error = 0.0
        aplicar_pwm(0, 0)
        print(f"[{ahora_ms} ms] CAIDA -> Inclinacion >= {ANGULO_CAIDA_DEG} deg (PWM 0/0)")

    # 5. Calculo del Controlador PID (Ecuacion exacta de la guia)
    ref_deg = trim_deg + cmd_avance_deg
    error_deg = ang_deg - ref_deg

    if estado == "ACTIVO":
        integral_error += error_deg * dt
        integral_error = limitar(integral_error, -150.0, 150.0) # Anti-windup

        u_pid = (Kp * error_deg) + (Ki * integral_error) + (Kd * gyro_dps)

        # Giro positivo hacia la derecha: aumenta rueda izquierda, disminuye derecha
        pwm_izq, pwm_der = aplicar_pwm(u_pid + cmd_giro_pwm, u_pid - cmd_giro_pwm)
    else:
        pwm_izq, pwm_der = aplicar_pwm(0, 0)

    # 6. Telemetria a 5 Hz (cada 200 ms)
    if (ahora_ms - ultimo_log_ms) >= TELEMETRIA_MS:
        ultimo_log_ms = ahora_ms
        fila = [
            ahora_ms,
            estado,
            round(ref_deg, 2),
            round(ang_deg, 2),
            round(error_deg, 2),
            round(gyro_dps, 2),
            pwm_izq,
            pwm_der
        ]
        registros_csv.append(fila)