"""Servidor HTTP basico para mostrar index.html en ESP32 con MicroPython.
No necesita RP2040, UART ni RPC.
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
