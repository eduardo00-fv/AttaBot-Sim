// El firmware del AttaBot, el mismo de los .ino, corriendo contra Webots.
//
// Reusa el hardware falso de las pruebas del firmware (Controller/tests) y le
// cambia dos cosas: el tiempo lo marca Webots y la red pasa por el controlador
// (webots/controllers/attabot_firmware/attabot_real.py). El fuente del firmware
// no se copia aca: se compila desde su repositorio (compilar.sh).
//
// Protocolo por stdin/stdout, una linea por mensaje:
//   entra  U <ip> <texto>                   datagrama que recibe el robot
//   entra  S <ms> <rumbo> <izq> <der> <prox> <irIzq> <irDer> <r> <g> <b> <c>
//          sensores (grados, mm de rueda) y permiso para correr <ms>
//   sale   T <ip> <texto>                   datagrama que manda el robot
//   sale   M <izq> <der>                    velocidad de rueda media, mm/s

#define FIRMWARE_COMPLETO   // el String y el Serial completos del stub
// delay() del stub solo adelanta el reloj; aca tiene que mover el mundo.
#define delay delayDelStub
#include <Arduino.h>
#undef delay
void delay(unsigned long ms);

#include <IPAddress.h>
#include <deque>
#include <iostream>
#include <vector>

// UDP con cola: el del stub guarda un solo datagrama y no sabe el destino.
#define WIFIUDP_STUB_H
struct UdpFalso {
	std::vector<std::string> enviados;   // los usa robot_falso.h; aca vacio
	std::string entrante;
	IPAddress origen;
	std::deque<std::pair<IPAddress, std::string>> cola;
};
inline UdpFalso udpFalso;

class WiFiUDP {
public:
	uint8_t begin(uint16_t) { return 1; }
	int beginPacket(IPAddress ip, uint16_t) {
		destino = ip;
		actual.clear();
		return 1;
	}
	size_t write(const uint8_t *d, size_t n) {
		actual.append(reinterpret_cast<const char *>(d), n);
		return n;
	}
	int endPacket() {
		for (char &c : actual) {
			if (c == '\n' || c == '\r') {
				c = ' ';
			}
		}
		std::cout << "T " << destino.toString() << ' ' << actual << '\n';
		return 1;
	}
	int parsePacket() {
		if (udpFalso.cola.empty()) {
			return 0;
		}
		udpFalso.origen = udpFalso.cola.front().first;
		pendiente = udpFalso.cola.front().second;
		udpFalso.cola.pop_front();
		return (int)pendiente.size();
	}
	int read(char *b, size_t n) {
		size_t k = std::min(pendiente.size(), n);
		std::memcpy(b, pendiente.data(), k);
		return (int)k;
	}
	IPAddress remoteIP() { return udpFalso.origen; }

private:
	IPAddress destino;
	std::string actual, pendiente;
};

#include "robot_falso.h"

namespace {

// Motor ajustado con las trazas PWM/encoder de Atta_1 del 2026-12-18 (575 pasos
// de un MOVE): no arranca hasta ~66 % de PWM, el roce equivale a un 30 % y a
// plena marcha da ~135 mm/s. tauS sale de un compromiso: la traza sola prefiere
// 0.1-0.2 s, pero asi un TURN rodaria varios grados despues de frenar y los
// reales ruedan 0.5 (mediana de 66 giros, ver src/movimiento/giro.h).
const double velMaxMmS = 135, roce = 0.30, arranque = 0.66, tauS = 0.06;
const double correccion = 0.2;   // parte del error contra Webots por ventana

struct Motor {
	Rueda &r;
	double ganancia = 1;   // desbalance entre los dos motores
	double v = 0, x = 0, suma = 0, ajuste = 0;

	void Paso() {
		double plena = (double)((1UL << bitsPin[r.adelante]) - 1);
		double u = ((double)dutyPin[r.adelante] - (double)dutyPin[r.atras]) / plena;
		double sentido = v != 0 ? (v > 0 ? 1 : -1) : (u > 0 ? 1 : -1);
		if (v != 0 || std::fabs(u) >= arranque) {
			double meta = velMaxMmS * ganancia / (1 - roce) * (u - roce * sentido);
			v += (meta - v) * 0.001 / tauS;
			// El roce frena pero no empuja hacia atras.
			if (v * sentido < 0 && std::fabs(u) < arranque) {
				v = 0;
			}
		}
		suma += v;
		x += v * 0.001 + ajuste;
		long pulsos = std::lround(x / r.mmPulso);
		while (r.pulsos != pulsos) {
			r.pulsos += pulsos > r.pulsos ? 1 : -1;
			r.Escribir();
		}
	}
};
Motor mIzq{izq}, mDer{der};
int quedan = 0, ventana = 0;

// Cierra la ventana: entrega la velocidad media y espera los sensores nuevos.
void Intercambio() {
	double n = std::max(ventana, 1);
	std::cout << "M " << mIzq.suma / n << ' ' << mDer.suma / n << '\n' << std::flush;
	mIzq.suma = mDer.suma = 0;
	std::string linea;
	while (std::getline(std::cin, linea)) {
		if (linea[0] == 'U') {
			size_t e = linea.find(' ', 2);
			IPAddress ip;
			ip.fromString(String(linea.substr(2, e - 2)));
			udpFalso.cola.emplace_back(ip, linea.substr(e + 1));
			continue;
		}
		double xi, xd;
		int prox, irI, irD, r, g, b, c;
		if (std::sscanf(linea.c_str(), "S %d %lf %lf %lf %d %d %d %d %d %d %d", &ventana,
		                &rumboFalso, &xi, &xd, &prox, &irI, &irD, &r, &g, &b, &c) != 11 ||
		    ventana <= 0) {
			std::cerr << "linea mal formada: " << linea << '\n';
			std::exit(2);
		}
		proximidadFalsa = (uint8_t)prox;
		colorFalso = {(uint16_t)r, (uint16_t)g, (uint16_t)b, (uint16_t)c};
		// Los HW-488 dan LOW con obstaculo, y solo mientras estan habilitados;
		// el firmware ya ignora la lectura cuando los apaga.
		flanco(leftInfraredSensor, irI ? LOW : HIGH);
		flanco(rightInfraredSensor, irD ? LOW : HIGH);
		mIzq.ajuste = (xi - mIzq.x) * correccion / ventana;
		mDer.ajuste = (xd - mDer.x) * correccion / ventana;
		quedan = ventana;
		return;
	}
	std::exit(0);   // Webots cerro
}

void UnMs() {
	if (quedan == 0) {
		Intercambio();
	}
	quedan--;
	relojFalso++;
	mIzq.Paso();
	mDer.Paso();
}

}  // namespace

void delay(unsigned long ms) {
	while (ms--) {
		UnMs();
	}
}

// Uso: robot_webots <semilla> <ganancia motor izq> <ganancia motor der>
int main(int argc, char **argv) {
	if (argc != 4) {
		std::cerr << "uso: robot_webots <semilla> <motor izq> <motor der>\n";
		return 2;
	}
	std::ios::sync_with_stdio(false);
	semillaFalsa = (uint32_t)std::atol(argv[1]);
	mIzq.ganancia = std::atof(argv[2]);
	mDer.ganancia = std::atof(argv[3]);
	nivelPin[leftInfraredSensor] = nivelPin[rightInfraredSensor] = HIGH;
	nivelPin[batteryStatus] = HIGH;
	bitsPin[izq.adelante] = bitsPin[izq.atras] = 14;   // hasta iniciarMotores()
	bitsPin[der.adelante] = bitsPin[der.atras] = 14;
	WiFi.estado = WL_CONNECTED;
	setup();
	for (;;) {
		UnMs();
		loop();
	}
}
