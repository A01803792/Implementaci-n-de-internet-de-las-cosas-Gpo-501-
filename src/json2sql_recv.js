if (!msg.payload || typeof msg.payload !== 'object') {
  node.warn("Payload inválido o vacío para medición");
  return null;
}

let sensor = parseInt(msg.payload.sensor, 10);
let fecha = msg.payload.fecha;
let valor = parseFloat(msg.payload.valor);

if (isNaN(sensor) || sensor < 0) {
  node.warn("Sensor ID inválido: " + msg.payload.sensor);
  return null;
}

if (isNaN(valor) || valor == 0) {
  node.warn("Valor numérico inválido: " + valor);
  return null;
}

if (!fecha) {
  node.warn("Fecha ausente");
  return null;
}

msg.topic = "INSERT INTO medicion (sensor, fecha, valor) VALUES (?, ?, ?)";
msg.payload = [sensor, fecha, valor];
return msg;
