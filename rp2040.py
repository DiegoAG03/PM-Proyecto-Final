"""
RP2040 - Mandelbrot 640x480, MicroPython, 2 nucleos.
"""

import time
import gc
import _thread
import micropython
from machine import Pin, UART

W, H           = 640, 480
MAX_ITER            = 200
BAUD             = 921600
ACK_BYTE           = 0x06  # ACK del ESP32 al recibir cada fila
ACK_TIMEOUT_MS    = 15000
FRAME_LEN = 2 + 2 + W + 1  # 645 bytes a 640x480

uart = UART(0, baudrate=BAUD, tx=Pin(0), rx=Pin(1), txbuf=2048, rxbuf=512, timeout=0)

pkt0 = bytearray(FRAME_LEN)
pkt1 = bytearray(FRAME_LEN)
# FIN ampliado: FF FE | modo(1) | rp_ms(4) | core0_us(4) | core1_us(4) | XOR(1).
FIN_LEN = 16
end_pkt = bytearray(FIN_LEN)
PING_REPLY = b'\xAA\x50RP2040'
tx_lock = _thread.allocate_lock()

# Variables intercambiadas entre el Core 0 y el trabajador persistente del Core 1
c1_started = False
c1_go = False
c1_done = True
c1_step = 2
c1_row_start = 1
c1_max_iter = 200
c1_send = True
c1_rows = 0
c1_error = None
c1_compute_us = 0  # acumulado de las llamadas del Core 1 (microsegundos)


# Kernel Viper: calcula los 640 pixeles de una fila de Mandelbrot.
# Empaqueta los contadores de iteracion (8 bits) y el checksum XOR de la fila.
@micropython.viper
def compute_row(pkt: ptr8, y: int, max_it: int):
    """Calcula una fila con aritmetica de punto fijo Q17.14.

    Ventana: real [-2.2,1.0], imaginario [1.2,-1.2].
    NOTA: la cuantizacion puede generar ligeras diferencias respecto a float.
    """

    pkt[0] = 0xAA
    pkt[1] = 0x55
    row_hi = (y >> 8) & 255
    row_lo = y & 255
    pkt[2] = row_hi
    pkt[3] = row_lo
    chk = row_hi ^ row_lo

    ci = 19661 - (y * 39322) // (480 - 1)
    x = 0
    while x < 640:
        cr = -36045 + (x * 52429) // (640 - 1)
        zr = 0
        zi = 0
        it = 0
        while it < max_it:
            # Evitar multiplicaciones que desborden el entero nativo de 32 bits.
            if zr > 32768 or zr < -32768 or zi > 32768 or zi < -32768:
                break
            zr2 = (zr * zr) >> 14
            zi2 = (zi * zi) >> 14
            if (zr2 + zi2) > 65536:
                break
            new_zi = ((zr * zi) >> 13) + ci
            zr = (zr2 - zi2) + cr
            zi = new_zi
            it += 1
        pkt[4 + x] = it  # dato RAW, NO escalado a 255
        chk ^= it
        x += 1
    pkt[4 + 640] = chk & 255


# Escribe un valor entero de 32 bits en orden big-endian.
# Se usa para transmitir los tiempos del trabajo en el paquete FIN.
def put_u32_be(buffer, index, value):
    """Guarda un entero sin signo de 32 bits en big-endian."""
    buffer[index]     = (value >> 24) & 0xFF
    buffer[index + 1] = (value >> 16) & 0xFF
    buffer[index + 2] = (value >> 8) & 0xFF
    buffer[index + 3] = value & 0xFF


# Transmite un paquete UART de forma exclusiva mediante tx_lock.
# Mantiene el bloqueo hasta recibir ACK para que ambos nucleos no mezclen paquetes.
def send_packet(packet, expect_ack=True):
    """Envio UART de UNA trama con control de flujo por ACK.

    La RP2040 no comienza otra fila hasta que el ESP32 confirme
    que recibio, verifico y pudo enviar la anterior por HTTP.
    El lock cubre tanto el envio como la espera del ACK para
    evitar que los dos nucleos consuman el ACK del otro.
    """
    tx_lock.acquire()
    try:
        pos = 0
        view = memoryview(packet)
        while pos < len(packet):
            n = uart.write(view[pos:])
            if n:
                pos += n
            else:
                time.sleep_us(200)

        if expect_ack:
            ack = read_exact(1, ACK_TIMEOUT_MS)
            if ack is None:
                raise OSError('Sin ACK del ESP32: timeout (15 s)')
            if ack[0] != ACK_BYTE:
                raise ValueError('ACK inesperado desde ESP32: {}'.format(ack[0]))
    finally:
        tx_lock.release()


# Trabajador persistente del nucleo 1 de la RP2040.
# Espera c1_go, calcula las filas asignadas, las envia y publica resultado/errores.
def core1_worker():
    global c1_go, c1_done, c1_rows, c1_error, c1_compute_us
    while True:
        if not c1_go:
            time.sleep_us(200)
            continue
        c1_go = False
        y = c1_row_start
        step = c1_step
        max_it = c1_max_iter
        transmit = c1_send
        count = 0
        measured_us = 0
        c1_error = None
        try:
            while y < H:
                t_calc = time.ticks_us()
                compute_row(pkt1, y, max_it)
                measured_us += time.ticks_diff(time.ticks_us(), t_calc)
                if transmit:
                    send_packet(pkt1)
                count += 1
                y += step
        except Exception as err:
            c1_error = str(err)
            print('[RP CORE1 ERROR]', c1_error)
        finally:
            c1_compute_us = measured_us
            c1_rows = count
            # Publicar done al FINAL: Core 0 ya puede leer ambas métricas.
            c1_done = True


# Inicia una sola vez el hilo que ejecuta core1_worker en el segundo nucleo.
# No crea un nuevo hilo en cada solicitud del navegador.
def ensure_core1():
    global c1_started
    if not c1_started:
        gc.collect()
        _thread.start_new_thread(core1_worker, ())
        c1_started = True
        time.sleep_ms(30)


# Distribuye las filas entre Core 0, Core 1 y, en modo 3, el ESP32.
# Mide el tiempo RP2040 y envia FIN con tiempos acumulados de ambos nucleos.
def run_mode(mode, max_iter, tx_uart=True):
    """Reparte filas entre los 2 nucleos y opcionalmente las envia por UART."""
    global c1_go, c1_done, c1_row_start, c1_step, c1_max_iter, c1_send, c1_rows, c1_error, c1_compute_us
    if mode not in (1, 2, 3) or not 1 <= max_iter <= MAX_ITER:
        return None

    t0 = time.ticks_ms()
    c1_rows = 0
    c1_compute_us = 0
    c1_error = None
    if mode == 1:
        start, step = 0, 1
    elif mode == 2:
        start, step = 0, 2
        c1_done = False
        c1_row_start, c1_step = 1, 2
        c1_max_iter, c1_send = max_iter, tx_uart
        c1_go = True
    else:
        # ESP32 debe calcular filas y%3 == 2.
        start, step = 0, 3
        c1_done = False
        c1_row_start, c1_step = 1, 3
        c1_max_iter, c1_send = max_iter, tx_uart
        c1_go = True

    rows0 = 0
    core0_compute_us = 0
    for y in range(start, H, step):
        t_calc = time.ticks_us()
        compute_row(pkt0, y, max_iter)
        core0_compute_us += time.ticks_diff(time.ticks_us(), t_calc)
        if tx_uart:
            send_packet(pkt0)
        rows0 += 1
    if mode != 1:
        while not c1_done:
            time.sleep_us(200)

    if c1_error is not None:
        raise OSError('Fallo del Core 1: {}'.format(c1_error))

    elapsed = time.ticks_diff(time.ticks_ms(), t0)
    if tx_uart:
        end_pkt[0] = 0xFF
        end_pkt[1] = 0xFE
        end_pkt[2] = mode
        put_u32_be(end_pkt, 3, elapsed)
        put_u32_be(end_pkt, 7, core0_compute_us)
        put_u32_be(end_pkt, 11, c1_compute_us)
        checksum = 0
        for value in end_pkt[2:FIN_LEN - 1]:
            checksum ^= value
        end_pkt[FIN_LEN - 1] = checksum
        send_packet(end_pkt, expect_ack=False)
    print('[RP] modo={} iter={} filas C0={} C1={} rp={} ms C0={:.2f} ms C1={:.2f} ms'.format(
        mode, max_iter, rows0, c1_rows, elapsed,
        core0_compute_us / 1000, c1_compute_us / 1000))
    return elapsed, rows0, c1_rows


# Recibe n bytes de UART aunque lleguen por fragmentos.
# Devuelve None si se agota el tiempo; lo usa send_packet para esperar ACK.
def read_exact(n, timeout_ms=1000):
    buf = bytearray(n)
    i = 0
    deadline = time.ticks_add(time.ticks_ms(), timeout_ms)
    while i < n:
        available = uart.any()
        if available:
            data = uart.read(min(n - i, available))
            if data:
                buf[i:i + len(data)] = data
                i += len(data)
                continue
        if time.ticks_diff(deadline, time.ticks_ms()) <= 0:
            return None
        time.sleep_us(150)
    return buf


# Imprime en Thonny el uso del heap compartido de MicroPython en la RP2040.
# No separa el consumo de RAM del Core 0 y del Core 1.
def memory_info(label):
    used = gc.mem_alloc()
    free = gc.mem_free()
    total = used + free

    usage = (used * 100 / total) if total else 0

    print('[RP2040 RAM] {}'.format(label))
    print('  Ocupada: {} bytes'.format(used))
    print('  Libre:   {} bytes'.format(free))
    print('  Uso:     {:.2f}%'.format(usage))


# Inicia el trabajador del Core 1 y espera comandos UART desde el ESP32.
# Interpreta modo/iteraciones, atiende ping y ejecuta run_mode().
def main():
    ensure_core1()
    while uart.any():
        uart.read()
    print('[RP] Listo: {}x{}, UART0: {}'.format(W, H, BAUD))
    state = 0
    while True:
        if not uart.any():
            time.sleep_us(250)
            continue
        b = uart.read(1)
        if not b:
            continue
        value = b[0]
        if state == 0:
            state = 1 if value == 0xAA else 0
        elif state == 1:
            if value == 0x55:
                rest = read_exact(4)
                if rest and (rest[0] ^ rest[1] ^ rest[2]) == rest[3]:
                    cmd = rest[0]
                    max_it = (rest[1] << 8) | rest[2]
                    if cmd == 0:
                        send_packet(PING_REPLY, expect_ack=False)
                    elif cmd in (1, 2, 3):
                        try:
                            memory_info("Antes de Mandelbrot")
                            run_mode(cmd, max_it)
                            memory_info("Despues de Mandelbrot")
                        except Exception as err:
                            print('[RP ERROR]', err)
                            # No enviamos FIN: la respuesta HTTP del ESP32
                            # debe fallar y no fingir una imagen completa.
                state = 0
            else:
                state = 1 if value == 0xAA else 0


if __name__ == '__main__':
    main()