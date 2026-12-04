if (!msg.payload || typeof msg.payload !== 'object') {
  node.warn("Payload inválido o vacío para medición");
  return null;
}

let sensor = parseInt(msg.payload.sensor, 10);
let fecha = msg.payload.fecha;
let severidad = parseInt(msg.payload.severidad, 10);
let descripcion = msg.payload.descripcion;

if (isNaN(sensor) || sensor < 0) {
  node.warn("Sensor ID inválido: " + msg.payload.sensor);
  return null;
}

if (!fecha) {
  node.warn("Fecha ausente");
  return null;
}

if (isNaN(severidad) || severidad < 1 || severidad > 5) {
  node.warn("Severidad inválida: " + severidad);
  return null;
}

if (!descripcion) {
  node.warn("Descripción vacía");
  return null;
}

msg.topic = "INSERT INTO alarma (sensor, fecha, severidad, descripcion) VALUES (?, ?, ?, ?)";
msg.payload = [sensor, fecha, severidad, descripcion];
return msg;
