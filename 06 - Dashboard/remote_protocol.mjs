export const SERVICE = "22840160-0416-48b9-8d20-9b16786ac219";
const TELEMETRY = "22840161-0416-48b9-8d20-9b16786ac219";
const COMMAND = "22840162-0416-48b9-8d20-9b16786ac219";
const FILE_DATA = "22840164-0416-48b9-8d20-9b16786ac219";
const RESPONSE = "22840163-0416-48b9-8d20-9b16786ac219";
const decoder = new TextDecoder();
const encoder = new TextEncoder();
const sleep = (ms) => new Promise((resolve) => setTimeout(resolve, ms));

export function axes(keys) {
  return { forward: Number(keys.has("ArrowUp")) - Number(keys.has("ArrowDown")),
    turn: Number(keys.has("ArrowRight")) - Number(keys.has("ArrowLeft")) };
}

export function stick(x, y) {
  const length = Math.hypot(x, y);
  if (length < .12) return { forward: 0, turn: 0 };
  return { forward: -y / Math.max(1, length), turn: x / Math.max(1, length) };
}

export function telemetry(line) {
  if (!line.startsWith("T ")) return null;
  const fields = line.slice(2).split(",");
  return fields.length >= 26 ? { mode: fields[1], pitch: Number(fields[9]),
    shaft: Number(fields[12]) } : null;
}

export class RobotBluetooth {
  async connect() {
    this.device = await navigator.bluetooth.requestDevice({ filters: [{ services: [SERVICE] }] });
    const server = await this.device.gatt.connect();
    const service = await server.getPrimaryService(SERVICE);
    this.telemetry = await service.getCharacteristic(TELEMETRY);
    this.command = await service.getCharacteristic(COMMAND);
    this.response = await service.getCharacteristic(RESPONSE);
    await this.telemetry.readValue();
    this.fileData?.removeEventListener("characteristicvaluechanged", this.receiveFile);
    this.fileData = null;
    try {
      const fileData = await service.getCharacteristic(FILE_DATA);
      await fileData.startNotifications();
      fileData.addEventListener("characteristicvaluechanged", this.receiveFile);
      this.fileData = fileData;
    } catch { /* Older firmware and browsers use the compatible read path. */ }
  }

  get connected() { return Boolean(this.device?.gatt.connected); }

  async sample() {
    return telemetry(decoder.decode(await this.telemetry.readValue()));
  }

  async sampleLine() {
    return decoder.decode(await this.telemetry.readValue()).trim();
  }

  receiveFile = (event) => {
    const packet = event.target.value;
    if (packet.byteLength <= 8 || packet.getUint32(0, true) !== this.fileToken) return;
    const bytes = new Uint8Array(packet.buffer, packet.byteOffset + 8, packet.byteLength - 8);
    this.fileSink?.(packet.getUint32(4,true), bytes);
  };

  async startFile(id, offset, sink) {
    this.fileToken = crypto.getRandomValues(new Uint32Array(1))[0];
    this.fileSink = sink;
    await this.write(this.fileToken.toString(16).padStart(8,"0"), `log burst ${id} ${offset}`);
  }

  async write(token, command) {
    const bytes = encoder.encode(`${token} ${command}`);
    if (this.command.writeValueWithResponse) await this.command.writeValueWithResponse(bytes);
    else await this.command.writeValue(bytes);
  }

  async request(command) {
    const token = crypto.getRandomValues(new Uint32Array(1))[0].toString(16).padStart(8, "0");
    await this.write(token,command);
    const deadline = performance.now() + 1800;
    while (this.connected && performance.now() < deadline) {
      const reply = decoder.decode(await this.response.readValue()).trim();
      if (reply.startsWith(`${token} E `)) return reply.slice(11);
      await sleep(15);
    }
    throw new Error("The Nano did not reply.");
  }
}

export function crc32(bytes) {
  let crc = 0xffffffff;
  for (const byte of bytes) {
    crc ^= byte;
    for (let bit = 0; bit < 8; bit++) crc = (crc >>> 1) ^ (crc & 1 ? 0xedb88320 : 0);
  }
  return (crc ^ 0xffffffff) >>> 0;
}

export function runMetadata(bytes, expected, id) {
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  const version = decoder.decode(bytes.subarray(0, 8));
  if (bytes.length < 164 || !["BBRUN01\0", "BBRUN02\0"].includes(version) ||
      view.getUint32(bytes.length - 4, true) !== expected || crc32(bytes.subarray(0, -4)) !== expected) {
    throw new Error("Run checksum failed. The Nano still has its copy.");
  }
  const count = view.getUint32(24, true);
  if (view.getUint32(28, true) !== 80 || bytes.length !== 164 + 80 * count ||
      view.getBigUint64(16, true) < BigInt(count)) throw new Error("Invalid run length.");
  if (version === "BBRUN02\0" && view.getBigUint64(144, true).toString(16).padStart(16,"0") !== id) {
    throw new Error("Run ID does not match the file.");
  }
  return { duration: Number(view.getBigUint64(8, true)) / 1e6, count,
    reason: decoder.decode(bytes.subarray(64, 160)).split("\0")[0] };
}
