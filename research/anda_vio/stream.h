// Protocolo binario de entrada del motor (little-endian, por tubería o socket).
// Cada paquete: Header + len bytes.
//   'I' IMU:     6 double (gyro rad/s xyz, acelerómetro m/s² xyz)
//   'F' estéreo: uint32 ancho, uint32 alto, izquierda, derecha (8 bits sin comprimir)
// t_ns usa el reloj del sensor; sent_ns es CLOCK_MONOTONIC al entregar (mide latencia en el mismo equipo).
#pragma once
#include <cstdint>
#include <cstdio>
#include <ctime>

struct Header {
  char type;
  char pad[3];
  uint32_t len;
  int64_t t_ns;
  int64_t sent_ns;
};
static_assert(sizeof(Header) == 24, "wire format");

inline int64_t clock_ns(clockid_t id = CLOCK_MONOTONIC) {
  timespec t;
  clock_gettime(id, &t);
  return t.tv_sec * 1000000000LL + t.tv_nsec;
}
