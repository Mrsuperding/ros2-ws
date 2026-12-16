import select, socket, threading, time
import paramiko

HOST, USER, PW = '10.83.15.209', 'root', '7A6v5408151'
LOCAL_PORT = 9090

client = paramiko.SSHClient()
client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
client.connect(HOST, username=USER, password=PW, timeout=15)
transport = client.get_transport()

def handler(chan, sock):
    try:
        while True:
            r, _, _ = select.select([chan, sock], [], [], 300)
            if not r:
                break
            if chan in r:
                data = chan.recv(4096)
                if not data:
                    break
                sock.sendall(data)
            if sock in r:
                data = sock.recv(4096)
                if not data:
                    break
                chan.sendall(data)
    finally:
        sock.close()
        chan.close()

server = socket.socket()
server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
server.bind(('127.0.0.1', LOCAL_PORT))
server.listen(5)
print('tunnel listening on 127.0.0.1:%d' % LOCAL_PORT, flush=True)

while True:
    client_sock, _ = server.accept()
    chan = transport.open_channel('direct-tcpip', ('127.0.0.1', 9090), ('127.0.0.1', 0))
    if chan is None:
        client_sock.close()
        continue
    threading.Thread(target=handler, args=(chan, client_sock), daemon=True).start()
