#include <ESP8266WiFi.h>
#include <WiFiUdp.h>

// Konfigurasi Hotspot
const char* apSSID = "mobile AGV"; // Nama Hotspot
const char* apPassword = "0987654321"; // Password Hotspot (min. 8 karakter)

// Konfigurasi UDP
WiFiUDP udp;
IPAddress targetIP(192, 168, 4, 2); // IP tujuan (biasanya IP client)
unsigned int targetPort = 54322; // Port tujuan
unsigned int localPort = 12345; // Port lokal ESP-01

// Buffer untuk komunikasi
#define SERIAL_BUFFER_SIZE 64 //4096
char serialBuffer[SERIAL_BUFFER_SIZE];
#define UDP_RECEIVE_BUFFER_SIZE 16
char udpBuffer[UDP_RECEIVE_BUFFER_SIZE];

void setup() {
  Serial.begin(115200); // Inisialisasi Serial
  Serial.setTimeout(0); // Non-blocking mode untuk Serial
  
  // Konfigurasi Access Point dengan Channel 11
  WiFi.softAP(apSSID, apPassword, 11); // Parameter ketiga adalah channel (1-13)
  
  //Serial.print("Hotspot dibuat dengan channel: ");
  Serial.println(11);
  //Serial.print("IP Address: ");
  Serial.println(WiFi.softAPIP()); // Cetak IP Address Hotspot
  
  // Inisialisasi UDP
  udp.begin(localPort);
  Serial.print("UDP server dimulai di port: ");
  Serial.println(localPort);
}

void loop() {
  // Proses pengiriman dan penerimaan data secara paralel
  handleSerialToUDP(); // Kirim data dari Serial ke UDP
  handleUDPToSerial(); // Terima data dari UDP dan kirim ke Serial
}

// Fungsi untuk membaca data dari Serial dan mengirim melalui UDP
void handleSerialToUDP() {
  static int serialIndex = 0; // Posisi indeks dalam buffer serial
  
  while (Serial.available()) {
    char c = Serial.read();
    
    if (c == '\n' || serialIndex >= SERIAL_BUFFER_SIZE - 1) {
      serialBuffer[serialIndex] = '\0'; // Null-terminate string
      
      udp.beginPacket(targetIP, targetPort);
      udp.write(serialBuffer);
      udp.endPacket();
      
      serialIndex = 0; // Reset buffer
    }
    else {
      serialBuffer[serialIndex++] = c;
    }
  }
}

// Fungsi untuk menerima data UDP dan mengirimnya ke Serial
void handleUDPToSerial() {
  int packetSize = udp.parsePacket();
  
  if (packetSize > 0) {
    int len = udp.read(udpBuffer, UDP_RECEIVE_BUFFER_SIZE - 1);
    
    if (len > 0) {
      udpBuffer[len] = '\0'; // Null-terminate string
      Serial.println(udpBuffer);
    }
  }
}