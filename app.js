const http = require("http");

const server = http.createServer((req, res) => {
  res.end("Hola! Este es mi servicio web corriendo dentro de un contenedor.");
});

const port = process.env.PORT || 3000;
server.listen(port, () => {
  console.log("Servidor escuchando en el puerto " + port);
});
