import socket
import csv
import time

def load_responses(csv_file):
    responses = []
    with open(csv_file, newline='', encoding='utf-8') as file:
        reader = csv.reader(file)
        for row in reader:
            if row:
                responses.append(row[0]+"\t"+row[1]+"\t"+row[2]+"\t"+row[3]+"\t"+row[4]+"\t"+row[5])
    return responses if responses else ["Default response"]

def udp_echo_server(port, responses):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("10.120.66.165", port))
    print(f"UDP sunucu {port} portunu dinliyor...")
    
    response_index = 0

    start = time.time()
    
    while True:
        
        data, addr = sock.recvfrom(1024)
        print(f"Alındı: {data.decode()} Kaynak: {addr}")
        
        # Cevap olarak sıradaki mesajı seç
        response_message = responses[min(response_index, len(responses) - 1)]
        response_index += 1

        if response_index==1:
            continue

        sock.sendto(response_message.encode(), addr)
        print(f"Yanıt gönderildi: {response_message}")
        print("Time: ",(time.time()-start)*1000)
        start = time.time()


if __name__ == "__main__":
    csv_dosyasi = "output_angles.csv"  # Cevapların bulunduğu CSV dosyası
    dinleme_portu = 34125  # Dinlenecek UDP portu
    
    cevap_listesi = load_responses(csv_dosyasi)
    udp_echo_server(dinleme_portu, cevap_listesi)

