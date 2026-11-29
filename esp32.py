"""Servidor HTTP y prueba de Mandelbrot secuencial en ESP32 con MicroPython.
La RP2040 y UART aun no intervienen.
"""

import network
import usocket
import utime


SSID = 'ESP32 - DAG'
PASSWORD = '12345678'
IP_ADDRESS = '192.168.1.1'

def setup_wifi():
    ap = network.WLAN(network.AP_IF)
    ap.active(False)
    ap.config(
        ssid=SSID,
        security=network.AUTH_WPA2_PSK,
        key=PASSWORD,
    )
    ap.active(True)
    ap.ifconfig((IP_ADDRESS, '255.255.255.0', IP_ADDRESS, IP_ADDRESS))

    while not ap.active():
        utime.sleep_ms(100)

    print('Punto de acceso iniciado:', SSID)
    print('Abrir en el navegador: http://%s/' % ap.ifconfig()[0])
    return ap

def send_all(client, data):
    while data:
        written = client.send(data)
        if not written:
            raise OSError('Conexion cerrada durante el envio')
        data = data[written:]

def serve_client(client):
    request = client.recv(1024)
    if not request:
        return

    request_line = request.split(b'\r\n', 1)[0]
    print('Solicitud:', request_line)
    parts = request_line.split(b' ')

    if len(parts) < 2 or parts[0] != b'GET':
        send_all(client, b'HTTP/1.1 405 Method Not Allowed\r\nConnection: close\r\n\r\n')
        return

    path = parts[1].split(b'?', 1)[0]
    
    # Solicitud para generar el patrón RGB
    if path == b'/api/pattern':
        print('[HTTP] Solicitud de patrón recibida')
        serveTestPattern(client)
        return

    if path == b'/api/mandelbrot':
        # Parametros de la peticion HTTP: /api/mandelbrot?max=200&mode=parallel
        max_iter = 200
        try:
            if b'?' in parts[1]:
                query = parts[1].split(b'?', 1)[1]
                for item in query.split(b'&'):
                    if item.startswith(b'max='):
                        max_iter = int(item.split(b'=', 1)[1])
        except (ValueError, IndexError):
            send_all(client, b'HTTP/1.1 400 Bad Request\r\nConnection: close\r\n\r\n')
            return

        print('[HTTP] Solicitud Mandelbrot recibida, max_iter:', max_iter)
        # Aun no se usa "mode": todo el calculo ocurre en ESP32.
        serveMandelbrot(client, max_iter)
        return

    if path not in (b'/', b'/index.html', b'/index.htm'):
        send_all(client, b'HTTP/1.1 404 Not Found\r\nContent-Type: text/plain\r\nConnection: close\r\n\r\n404 Not Found')
        return

    try:
        page = open('index.html', 'rb')
    except OSError:
        send_all(client, b'HTTP/1.1 500 Internal Server Error\r\nContent-Type: text/plain\r\nConnection: close\r\n\r\nNo se encontro index.html en el ESP32.')
        return

    with page:
        send_all(client,
                 b'HTTP/1.1 200 OK\r\n'
                 b'Content-Type: text/html; charset=utf-8\r\n'
                 b'Cache-Control: no-store\r\n'
                 b'Connection: close\r\n\r\n')
        while True:
            chunk = page.read(512)
            if not chunk:
                break
            send_all(client, chunk)

def serveTestPattern(client):
    """
    Genera un patrón RGB888 de 320x240 píxeles
    y transmite los datos mediante HTTP.
    """

    WIDTH = 320
    HEIGHT = 240
    CHANNELS = 3

    # Cantidad total de bytes
    total_bytes = WIDTH * HEIGHT * CHANNELS

    # Encabezado HTTP
    header = (
        'HTTP/1.1 200 OK\r\n'
        'Content-Type: application/octet-stream\r\n'
        'Content-Length: {}\r\n'
        'Cache-Control: no-store\r\n'
        'Connection: close\r\n'
        '\r\n'
    ).format(total_bytes)

    send_all(client, header.encode())

    # Buffer de una fila RGB888
    row = bytearray(WIDTH * CHANNELS)

    # Generación del patrón
    for y in range(HEIGHT):

        green = (y * 255) // (HEIGHT - 1)
        for x in range(WIDTH):
            
            index = x * CHANNELS
            red = (x * 255) // (WIDTH - 1)
            blue = 150

            row[index]     = red
            row[index + 1] = green
            row[index + 2] = blue

        # Transmitir la fila completa
        send_all(client, row)

    print('[PATTERN] Patron RGB enviado correctamente')


def mandelbrotPixel(cx, cy, max_iter):
    """
    Calcula cuántas iteraciones necesita un punto
    del plano complejo para superar el radio de escape.
    """
    zx = 0.0
    zy = 0.0

    for iteration in range(max_iter):
        zx2 = zx * zx
        zy2 = zy * zy

        # Verificar si el punto escapó
        if zx2 + zy2 > 4.0:
            return iteration

        # Calcular z(n+1) = z(n)^2 + c
        new_zx = zx2 - zy2 + cx
        new_zy = 2.0 * zx * zy + cy

        zx = new_zx
        zy = new_zy

    # No escapó dentro del límite establecido
    return max_iter


def serveMandelbrot(client, max_iter):
    """
    Genera el conjunto de Mandelbrot de 320x240
    y envía un byte de iteraciones por píxel vía HTTP.
    """
    WIDTH  = 320
    HEIGHT = 240

    # Límites del plano complejo
    X_MIN = -2.2
    X_MAX = 1.0
    Y_MIN = -1.2
    Y_MAX = 1.2

    # Validar límite de iteraciones
    if not (1 <= max_iter <= 200):
        send_all(
            client,
            b'HTTP/1.1 400 Bad Request\r\n'
            b'Connection: close\r\n\r\n'
        )
        return

    # Encabezado HTTP: 1 byte por píxel
    total_bytes = WIDTH * HEIGHT

    header = (
        'HTTP/1.1 200 OK\r\n'
        'Content-Type: application/octet-stream\r\n'
        'Content-Length: {}\r\n'
        'Cache-Control: no-store\r\n'
        'Connection: close\r\n'
        '\r\n'
    ).format(total_bytes)

    send_all(client, header.encode())

    # Incrementos en el plano complejo
    dx = (X_MAX - X_MIN) / (WIDTH - 1)
    dy = (Y_MAX - Y_MIN) / (HEIGHT - 1)

    # Buffer de una fila: 320 bytes
    row = bytearray(WIDTH)

    start_time = utime.ticks_ms()

    # Recorrer los 240 renglones
    for y in range(HEIGHT):

        cy = Y_MAX - y * dy

        # Recorrer los 320 píxeles de cada fila
        for x in range(WIDTH):

            cx = X_MIN + x * dx

            # Calcular las iteraciones de Mandelbrot
            iterations = mandelbrotPixel(
                cx, cy, max_iter
            )

            # Almacenar el resultado en un byte
            row[x] = iterations

        # Enviar la fila al navegador mediante HTTP
        send_all(client, row)

    elapsed = utime.ticks_diff(
        utime.ticks_ms(), start_time
    )

    print('[MANDELBROT] Imagen enviada')
    print('[MANDELBROT] Pixeles:', total_bytes)
    print('[MANDELBROT] Tiempo cálculo + envío:',
          elapsed, 'ms')


def main():
    ap = setup_wifi()
    server = usocket.socket(usocket.AF_INET, usocket.SOCK_STREAM)
    server.setsockopt(usocket.SOL_SOCKET, usocket.SO_REUSEADDR, 1)
    server.bind((ap.ifconfig()[0], 80))
    server.listen(2)
    print('Servidor HTTP escuchando en el puerto 80')

    try:
        while True:
            client, address = server.accept()
            print('Cliente conectado:', address)
            try:
                serve_client(client)
            except OSError as error:
                print('Error de conexion:', error)
            finally:
                client.close()
    finally:
        server.close()


if __name__ == '__main__':
    main()