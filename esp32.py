"""
ESP32 - Servidor web y puente UART para Mandelbrot.
"""

import network
import usocket as socket
import utime as time
from machine import UART, Pin

SSID       = 'ESP32 - DAG'
PASSWORD      = '12345678'
IP_ADDRESS = '192.168.1.1'
W, H           = 320, 240
UART_BAUD        = 115200
FRAME_LEN         = W + 5
MAX_ITER            = 200
READ_TIMEOUT_MS   = 15000

uart = None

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


def setup_uart():
    global uart
    uart = UART(2, baudrate=UART_BAUD, tx=Pin(17), rx=Pin(16), rxbuf=4096, txbuf=512, timeout=0)
    print('[UART] ESP32 UART2 115200, TX17 RX16')


def send_all(client, data):
    view = memoryview(data)
    pos = 0
    while pos < len(data):
        n = client.send(view[pos:])
        if not n:
            raise OSError('Cliente HTTP desconectado')
        pos += n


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


def serve_test_pattern(client):
    """Conserva prueba RGB888 de 320x240 hecha directamente en MicroPython."""
    respond_header = ('HTTP/1.1 200 OK\r\nContent-Type: application/octet-stream\r\n'
                      'Content-Length: {}\r\nCache-Control: no-store\r\n'
                      'Connection: close\r\n\r\n').format(W * H * 3)
    send_all(client, respond_header.encode())
    row = bytearray(W * 3)
    for y in range(H):
        g = (y * 255) // (H - 1)
        for x in range(W):
            offset = x * 3
            row[offset] = (x * 255) // (W - 1)
            row[offset + 1] = g
            row[offset + 2] = 150
        send_all(client, row)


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


def send_uart_all(data):
    pos = 0
    while pos < len(data):
        n = uart.write(data[pos:])
        if n:
            pos += n
        else:
            time.sleep_ms(1)


def flush_uart():
    time.sleep_ms(10)
    while uart.any():
        uart.read()


def command_packet(cmd, max_iter):
    hi = (max_iter >> 8) & 255
    lo = max_iter & 255
    return bytes((0xAA, 0x55, cmd, hi, lo, cmd ^ hi ^ lo))


def read_uart_packet(wait_ms=READ_TIMEOUT_MS):
    """Lee 1 paquete fila de 325 B o fin de 8 B; no asume read() atomico."""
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
        rest = read_exact_uart(6, wait_ms)
        packet = prefix + rest
        check = 0
        for value in packet[2:7]:
            check ^= value
        if check != packet[7]:
            raise ValueError('UART checksum de fin incorrecto')
        return 'done', packet
    raise ValueError('UART: encabezado inesperado {}'.format(prefix))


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
    respond(client, '200 OK', 'application/json', '{"status":"ok","device":"RP2040","baud":115200}')


def make_esp_row_packet(packet, y, max_iter, on_checkpoint=None):
    """Completa una fila EXACTAMENTE con el mismo Q17.14 que el worker RP.

    La funcion on_checkpoint permite vaciar periodicamente UART mientras
    MicroPython procesa el bloque, para evitar overrun del RX.
    """
    packet[0] = 0xAA
    packet[1] = 0x55
    packet[2] = (y >> 8) & 255
    packet[3] = y & 255
    chk = packet[2] ^ packet[3]
    ci = 19661 - (y * 39322) // 239
    for x in range(W):
        cr = -36045 + (x * 52429) // 319
        zr = 0
        zi = 0
        it = 0
        while it < max_iter:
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
        chk ^= it
        if on_checkpoint is not None and (x & 3) == 3:
            on_checkpoint()
    packet[-1] = chk & 255


def serve_rp_mandelbrot(client, mode, max_iter):
    """Un unico HTTP transmite filas etiquetadas sin framebuffer de 75 KiB.

    Cuerpo binario: 240 tramas (325 B) + END (8 B).
    En paralelo, el orden de filas puede ser diferente al orden de imagen.
    """
    # La respuesta HTTP se delimita por el cierre de conexion (sin Content-Length).
    # No usar esta ruta como RPC concurrente: el servidor queda ocupado hasta el fin.
    flush_uart()
    send_uart_all(command_packet(mode, max_iter))
    send_all(client, b'HTTP/1.1 200 OK\r\n'
                     b'Content-Type: application/octet-stream\r\n'
                     b'Cache-Control: no-store\r\nConnection: close\r\n\r\n')

    seen = bytearray(H)
    rp_count = 0
    esp_count = 0
    done_packet = None
    local = bytearray(FRAME_LEN)
    start = time.ticks_ms()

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
        send_all(client, packet)

    def drain_pending():
        # Se llama durante el calculo ESP: mantener el buffer UART vacio.
        # Puede pasar algun tiempo dentro de la recepcion de una trama completa.
        if done_packet is not None:
            return
        while uart.any():
            process_one_packet()
            if done_packet is not None:
                break

    if mode == 3:
        for y in range(2, H, 3):
            make_esp_row_packet(local, y, max_iter, drain_pending)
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
    send_all(client, done_packet)
    rp_ms = (done_packet[3] << 24) | (done_packet[4] << 16) | (done_packet[5] << 8) | done_packet[6]
    print('[OK] modo={} iter={} RP={} ESP={} rp_ms={} total_ms={}'.format(
        mode, max_iter, rp_count, esp_count, rp_ms,
        time.ticks_diff(time.ticks_ms(), start)))


def parse_query(raw_uri):
    params = {}
    if b'?' not in raw_uri:
        return params
    for item in raw_uri.split(b'?', 1)[1].split(b'&'):
        if b'=' in item:
            key, value = item.split(b'=', 1)
            params[key] = value
    return params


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
    elif path == b'/api/pattern':
        serve_test_pattern(client)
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


def main():
    ap = setup_wifi()
    setup_uart()
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((ap.ifconfig()[0], 80))
    srv.listen(2)
    print('[WEB] Abrir http://192.168.1.1/  (primero probar /api/ping)')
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
