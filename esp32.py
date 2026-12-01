"""
ESP32 - Servidor web y puente UART para Mandelbrot.
"""

import gc
import network
import usocket as socket
import utime as time
import micropython
from machine import UART, Pin

SSID       = 'ESP32 - DAG'
PASSWORD      = '12345678'
IP_ADDRESS = '192.168.1.1'
W, H           = 640, 480
UART_BAUD        = 921600
FRAME_LEN         = W + 5
MAX_ITER            = 200
READ_TIMEOUT_MS   = 15000
ACK_BYTE          = b"\x06" # Confirma cada paquete completo
FIN_LEN           = 16      # modo + rp_ms + core0_us + core1_us + XOR
ESP_STATS_LEN     = 11      # 'ES' + esp_calc_us (4) + esp_job_us (4) + XOR

# Cantidad de pixeles por bloque nativo; entre bloques se atiende UART.
VIPER_BLOCK_PIXELS = 16

uart = None

# Configura el ESP32 como punto de acceso Wi-Fi con IP fija.
# Devuelve la interfaz AP que utilizara el servidor HTTP.
def setup_wifi():
    ap = network.WLAN(network.AP_IF)
    ap.active(False)
    ap.config(ssid=SSID, security=network.AUTH_WPA2_PSK, key=PASSWORD)
    ap.active(True)
    ap.ifconfig((IP_ADDRESS, '255.255.255.0', IP_ADDRESS, IP_ADDRESS))
    while not ap.active():
        time.sleep_ms(100)
    print('[WIFI] AP:', SSID, 'IP:', ap.ifconfig()[0])
    return ap


# Inicializa UART2 del ESP32 para comunicarse con la RP2040.
# Usa GPIO17 (TX), GPIO16 (RX) y la velocidad definida en UART_BAUD.
def setup_uart():
    global uart
    uart = UART(2, baudrate=UART_BAUD, tx=Pin(17), rx=Pin(16), rxbuf=4096, txbuf=512, timeout=0)
    print('[UART] ESP32 UART2: {}'.format(UART_BAUD))


# Envia todos los bytes al cliente HTTP, incluso si send() es parcial.
# Genera un error si el cliente deja de aceptar los datos.
def send_all(client, data):
    view = memoryview(data)
    pos = 0
    while pos < len(data):
        n = client.send(view[pos:])
        if not n:
            raise OSError('Cliente HTTP desconectado')
        pos += n


# Construye y envia una respuesta HTTP con estado, tipo y longitud.
# Se utiliza para respuestas cortas como errores, ping y rutas no validas.
def respond(client, status, content_type, body):
    if isinstance(body, str):
        body = body.encode('utf-8')
    head = ('HTTP/1.1 ' + status + '\r\n'
            'Content-Type: ' + content_type + '\r\n'
            'Content-Length: ' + str(len(body)) + '\r\n'
            'Cache-Control: no-store\r\n'
            'Connection: close\r\n\r\n')
    send_all(client, head.encode())
    send_all(client, body)


# Entrega el archivo index.html al navegador en bloques de 512 bytes.
# Evita cargar la pagina HTML completa en la memoria del ESP32.
def serve_index(client):
    try:
        f = open('index.html', 'rb')
    except OSError:
        respond(client, '500 Internal Server Error', 'text/plain', 'Falta index.html')
        return
    with f:
        send_all(client, b'HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\n'
                        b'Cache-Control: no-store\r\nConnection: close\r\n\r\n')
        while True:
            chunk = f.read(512)
            if not chunk:
                break
            send_all(client, chunk)


# Lee exactamente count bytes de UART, aun cuando lleguen por partes.
# Si no llegan antes del timeout, informa el numero de bytes recibidos.
def read_exact_uart(count, timeout_ms):
    data = bytearray(count)
    pos = 0
    deadline = time.ticks_add(time.ticks_ms(), timeout_ms)
    while pos < count:
        n = uart.any()
        if n:
            piece = uart.read(min(n, count - pos))
            if piece:
                data[pos:pos + len(piece)] = piece
                pos += len(piece)
                continue
        if time.ticks_diff(deadline, time.ticks_ms()) <= 0:
            raise OSError('UART: tiempo de espera agotado ({}/{})'.format(pos, count))
        time.sleep_ms(1)
    return data


# Envia una secuencia completa de bytes por UART.
# Reintenta cuando la escritura es parcial o el transmisor no acepta datos.
def send_uart_all(data):
    pos = 0
    while pos < len(data):
        n = uart.write(data[pos:])
        if n:
            pos += n
        else:
            time.sleep_ms(1)


# Descarta los bytes pendientes del receptor UART antes de otro comando.
# Solo debe usarse cuando no hay un trabajo anterior aun transmitiendo.
def flush_uart():
    time.sleep_ms(10)
    while uart.any():
        uart.read()


# Crea el comando binario AA 55 + modo + iteraciones + checksum XOR.
# El ESP32 lo envia a la RP2040 para solicitar el procesamiento.
def command_packet(cmd, max_iter):
    hi = (max_iter >> 8) & 255
    lo = max_iter & 255
    return bytes((0xAA, 0x55, cmd, hi, lo, cmd ^ hi ^ lo))


# Reconoce paquetes de filas (AA 55) y el paquete final (FF FE).
# Comprueba el checksum XOR antes de entregar los datos al llamador.
def read_uart_packet(wait_ms=READ_TIMEOUT_MS):
    """Lee 1 fila (645 B) o FIN de 16 B; admite lecturas parciales."""
    prefix = read_exact_uart(2, wait_ms)
    if prefix == b'\xAA\x55':
        rest = read_exact_uart(FRAME_LEN - 2, wait_ms)
        packet = prefix + rest
        chk = packet[2] ^ packet[3]
        for value in packet[4:-1]:
            chk ^= value
        if chk != packet[-1]:
            raise ValueError('UART checksum incorrecto en fila {}'.format((packet[2]<<8)|packet[3]))
        return 'row', packet
    if prefix == b'\xFF\xFE':
        rest = read_exact_uart(FIN_LEN - 2, wait_ms)
        packet = prefix + rest
        check = 0
        for value in packet[2:FIN_LEN - 1]:
            check ^= value
        if check != packet[FIN_LEN - 1]:
            raise ValueError('UART checksum de fin incorrecto')
        return 'done', packet
    raise ValueError('UART: encabezado inesperado {}'.format(prefix))


# Comprueba que la RP2040 responde a traves de UART.
# Convierte la respuesta en un pequeno JSON para la ruta /api/ping.
def serve_ping(client):
    flush_uart()
    send_uart_all(command_packet(0, 0))
    try:
        reply = read_exact_uart(8, 2500)
        if reply != b'\xAA\x50RP2040':
            raise ValueError('Respuesta de ping inesperada: {}'.format(reply))
    except (ValueError, OSError) as ex:
        respond(client, '504 Gateway Timeout', 'text/plain; charset=utf-8', str(ex))
        return
    respond(client, '200 OK', 'application/json',
            '{"status":"ok","device":"RP2040","baud":%d}' % UART_BAUD)


# Kernel Viper: calcula Mandelbrot para un intervalo de pixeles de una fila.
# Escribe iteraciones de 8 bits con aritmetica de punto fijo Q17.14; no atiende UART.
@micropython.viper
def compute_esp_block(packet: ptr8, y: int, x_begin: int, x_end: int, max_it: int):
    """Calcula [x_begin, x_end) de una fila con la MISMA Q17.14 que RP2040.

    No hace llamadas a sockets ni UART. El buffer packet es un bytearray de
    al menos FRAME_LEN bytes; lo proporciona el wrapper MicroPython.
    """
    ci = 19661 - (y * 39322) // (480 - 1)
    x = x_begin
    while x < x_end:
        cr = -36045 + (x * 52429) // (640 - 1)
        zr = 0
        zi = 0
        it = 0
        while it < max_it:
            # Mantener el limite de producto de enteros nativos de 32 bits.
            if zr > 32768 or zr < -32768 or zi > 32768 or zi < -32768:
                break
            zr2 = (zr * zr) >> 14
            zi2 = (zi * zi) >> 14
            if zr2 + zi2 > 65536:
                break
            new_zi = ((zr * zi) >> 13) + ci
            zr = zr2 - zi2 + cr
            zi = new_zi
            it += 1
        packet[4 + x] = it
        x += 1


# Construye una fila del ESP32 usando el kernel Viper en bloques de 16 pixeles.
# Entre bloques atiende UART mediante on_checkpoint y al final calcula XOR.
def make_esp_row_packet(packet, y, max_iter, on_checkpoint=None):
    """Arma fila, ejecuta Viper por bloques y deja UART en MicroPython."""
    packet[0] = 0xAA
    packet[1] = 0x55
    packet[2] = (y >> 8) & 255
    packet[3] = y & 255

    x = 0
    calc_us = 0
    while x < W:
        limit = x + VIPER_BLOCK_PIXELS
        if limit > W:
            limit = W
        t_calc = time.ticks_us()
        compute_esp_block(packet, y, x, limit, max_iter)
        calc_us += time.ticks_diff(time.ticks_us(), t_calc)
        x = limit
        if on_checkpoint is not None:
            on_checkpoint()

    checksum = packet[2] ^ packet[3]
    for x in range(W):
        checksum ^= packet[4 + x]
    packet[-1] = checksum & 255
    # Suma solo bloques Viper, NO UART, checksum ni checkpoint.
    return calc_us


# Empaqueta tiempos del ESP32 para enviarlos al final del cuerpo HTTP.
# Formato ES + calculo_us(u32) + trabajo_us(u32) + checksum XOR: 11 bytes.
def make_esp_stats_packet(esp_compute_us, esp_job_us):
    """Pie HTTP: 'ES', calculo (4), duracion de trabajo (4) y XOR."""
    packet = bytearray(ESP_STATS_LEN)
    packet[0:2] = b'ES'
    packet[2] = (esp_compute_us >> 24) & 0xFF
    packet[3] = (esp_compute_us >> 16) & 0xFF
    packet[4] = (esp_compute_us >> 8) & 0xFF
    packet[5] = esp_compute_us & 0xFF
    packet[6] = (esp_job_us >> 24) & 0xFF
    packet[7] = (esp_job_us >> 16) & 0xFF
    packet[8] = (esp_job_us >> 8) & 0xFF
    packet[9] = esp_job_us & 0xFF
    check = 0
    for value in packet[:-1]:
        check ^= value
    packet[-1] = check
    return packet


# Coordina una solicitud completa de Mandelbrot y la transmite por HTTP.
# En modo distribuido calcula filas locales y retransmite las filas recibidas por UART.
def serve_rp_mandelbrot(client, mode, max_iter):
    """Un HTTP transmite filas etiquetadas sin almacenar un framebuffer completo.

    Cuerpo binario: H tramas (W+5 bytes) + FIN (16) + ES (11).
    En paralelo, el orden de filas puede ser diferente al orden de imagen.
    """
    # La respuesta HTTP se delimita por el cierre de conexion (sin Content-Length).
    # No usar esta ruta como RPC concurrente: el servidor queda ocupado hasta el fin.
    memory_info("Antes de Mandelbrot")
    flush_uart()
    send_uart_all(command_packet(mode, max_iter))
    send_all(client, b'HTTP/1.1 200 OK\r\n'
                     b'Content-Type: application/octet-stream\r\n'
                     b'Cache-Control: no-store\r\nConnection: close\r\n\r\n')

    seen = bytearray(H)
    rp_count = 0
    esp_count = 0
    esp_compute_us = 0
    done_packet = None
    local = bytearray(FRAME_LEN)
    job_start_us = time.ticks_us()

    # Funcion interna: procesa una fila UART o el paquete de finalizacion FIN.
    # Valida la fila, la envia al navegador y confirma su recepcion mediante ACK.
    def process_one_packet():
        nonlocal rp_count, done_packet
        kind, packet = read_uart_packet()
        if kind == 'done':
            if done_packet is not None:
                raise ValueError('Paquete de fin duplicado')
            if packet[2] != mode:
                raise ValueError('Modo de fin no coincide con solicitud')
            done_packet = packet
            return
        row = (packet[2] << 8) | packet[3]
        if row >= H or seen[row]:
            raise ValueError('Fila UART duplicada o fuera de rango: {}'.format(row))
        if mode == 3 and row % 3 == 2:
            raise ValueError('RP envio fila reservada al ESP32')
        seen[row] = 1
        rp_count += 1
        # Detenemos la RP2040 hasta que HTTP haya aceptado esta fila.
        send_all(client, packet)
        send_uart_all(ACK_BYTE)
        if rp_count % 40 == 0:
            print('[UART] Filas de RP recibidas y confirmadas:', rp_count)

    # Funcion interna: atiende paquetes UART que esperan en el receptor.
    # Evita acumular filas mientras el ESP32 calcula sus propios bloques Viper.
    def drain_pending():
        # Se llama durante el calculo ESP: mantener el buffer UART vacio.
        # Puede pasar algun tiempo dentro de la recepcion de una trama completa.
        if done_packet is not None:
            return
        while uart.any():
            process_one_packet()
            if done_packet is not None:
                break

    print('Inicio: modo={}, max_iter={}, baud={}'.format(mode, max_iter, UART_BAUD))
    if mode == 3:
        for y in range(2, H, 3):
            esp_compute_us += make_esp_row_packet(local, y, max_iter, drain_pending)
            if seen[y]:
                raise ValueError('Fila del ESP32 duplicada')
            seen[y] = 1
            esp_count += 1
            send_all(client, local)
            drain_pending()

    while done_packet is None:
        process_one_packet()

    if rp_count + esp_count != H or any(v != 1 for v in seen):
        raise ValueError('Imagen incompleta: RP={} ESP={} total={} de {}'.format(
            rp_count, esp_count, rp_count + esp_count, H))
    # El paquete FIN UART se reenvia intacto y despues anadimos telemetria ESP.
    send_all(client, done_packet)
    esp_job_us = time.ticks_diff(time.ticks_us(), job_start_us)
    send_all(client, make_esp_stats_packet(esp_compute_us, esp_job_us))
    rp_ms = (done_packet[3] << 24) | (done_packet[4] << 16) | (done_packet[5] << 8) | done_packet[6]
    print('[OK] modo={} iter={} RP={} ESP={} rp_ms={} esp_calc_ms={:.2f} esp_job_ms={:.2f}'.format(
        mode, max_iter, rp_count, esp_count, rp_ms,
        esp_compute_us / 1000, esp_job_us / 1000))
    memory_info("Despues de Mandelbrot")


# Separa los parametros de una URL HTTP en un diccionario de bytes.
# Permite recuperar el modo y el limite de iteraciones de la solicitud.
def parse_query(raw_uri):
    params = {}
    if b'?' not in raw_uri:
        return params
    for item in raw_uri.split(b'?', 1)[1].split(b'&'):
        if b'=' in item:
            key, value = item.split(b'=', 1)
            params[key] = value
    return params


# Interpreta la peticion GET y selecciona la ruta solicitada.
# Atiende HTML, favicon, ping, Mandelbrot y errores de solicitud.
def serve_client(client):
    request = client.recv(1024)
    if not request:
        return
    first = request.split(b'\r\n', 1)[0].split(b' ')
    print('[HTTP]', first[:2])
    if len(first) < 2 or first[0] != b'GET':
        respond(client, '405 Method Not Allowed', 'text/plain', 'Solo GET')
        return
    raw_uri = first[1]
    path = raw_uri.split(b'?', 1)[0]
    if path in (b'/', b'/index.html', b'/index.htm'):
        serve_index(client)
    elif path == b'/favicon.ico':
        respond(client, '204 No Content', 'text/plain', b'')
    elif path == b'/api/ping':
        serve_ping(client)
    elif path == b'/api/mandelbrot':
        q = parse_query(raw_uri)
        try:
            max_it = int(q.get(b'max', b'50'))
            mode_name = q.get(b'mode', b'parallel')
        except (ValueError, TypeError):
            respond(client, '400 Bad Request', 'text/plain', 'Parametros incorrectos')
            return
        mode = {b'sequential': 1, b'parallel': 2, b'distributed': 3}.get(mode_name)
        if mode is None or not (1 <= max_it <= MAX_ITER):
            respond(client, '400 Bad Request', 'text/plain', 'Modo o iteraciones fuera de rango')
            return
        serve_rp_mandelbrot(client, mode, max_it)
    else:
        respond(client, '404 Not Found', 'text/plain', '404')


# Muestra en Thonny la memoria ocupada y libre del heap de MicroPython.
# El porcentaje corresponde al heap administrado por GC, no a toda la RAM fisica.
def memory_info(label):
    used = gc.mem_alloc()
    free = gc.mem_free()
    total = used + free

    usage = (used * 100 / total) if total else 0

    print('[ESP32 RAM] {}'.format(label))
    print('  Ocupada: {} bytes'.format(used))
    print('  Libre:   {} bytes'.format(free))
    print('  Uso:     {:.2f}%'.format(usage))


# Inicia Wi-Fi, UART y el servidor HTTP; acepta un cliente a la vez.
# Cierra la conexion de cada cliente y muestra las excepciones de ejecucion.
def main():
    ap = setup_wifi()
    setup_uart()
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((ap.ifconfig()[0], 80))
    srv.listen(2)
    try:
        while True:
            client, address = srv.accept()
            print('[WEB] Cliente:', address)
            try:
                serve_client(client)
            except Exception as e:
                # Si fallo en medio del stream HTTP, el navegador reportara
                # respuesta incompleta (no se finge exito).
                import sys
                print('[ERROR]', e)
                sys.print_exception(e)
            finally:
                client.close()
    finally:
        srv.close()


if __name__ == '__main__':
    main()