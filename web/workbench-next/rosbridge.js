/* rosbridge 连接：订阅点云/路径/位姿，把解析后的数据交给上层。
 *
 * 只做连接与话题管理，不碰业务。断线自动重连，重连后重新订阅。
 * 上层通过 on(event, handler) 接收数据，不需要知道 roslib 细节。
 */
import { createRosbridgeDecoder } from "./vendor/rosbridge_decoder.js";
import { parsePointCloud2 } from "./map3d.js";
import { poseToMatrix, multiplyMatrix, transformPoints } from "./geometry.js";

const DECODER = createRosbridgeDecoder({});

/** 默认从当前页面的主机名推断 rosbridge 地址。 */
export function defaultRosbridgeUrl() {
  const protocol = location.protocol === "https:" ? "wss" : "ws";
  const host = location.hostname || "127.0.0.1";
  return `${protocol}://${host}:9090`;
}

export class RosBridge {
  constructor(options = {}) {
    this.url = options.url || defaultRosbridgeUrl();
    this.onEvent = options.onEvent || (() => {});
    this.ros = null;
    this.topics = new Map();
    this.connected = false;
    this._retryTimer = null;
    this._retryDelay = 2000;
  }

  connect(url) {
    if (url) this.url = url;
    this.disconnect();

    if (typeof window.ROSLIB === "undefined") {
      this.onEvent("error", { message: "roslib 未加载" });
      return;
    }

    const ros = new window.ROSLIB.Ros({
      url: this.url,
      // 自己接管解码，老版本 roslib 不会重组分片消息
      decode: DECODER,
    });
    this.ros = ros;

    ros.on("connection", () => {
      this.connected = true;
      this._retryDelay = 2000;
      this.onEvent("connected", { url: this.url });
      this._resubscribe();
    });

    ros.on("error", () => {
      this.onEvent("error", { message: "rosbridge 连接出错", url: this.url });
    });

    ros.on("close", () => {
      this.connected = false;
      this.topics.clear();
      this.onEvent("disconnected", { url: this.url });
      this._scheduleRetry();
    });
  }

  _scheduleRetry() {
    if (this._retryTimer) return;
    this._retryTimer = setTimeout(() => {
      this._retryTimer = null;
      // 已手动断开就不再重试
      if (!this.ros) return;
      this.connect();
    }, this._retryDelay);
    this._retryDelay = Math.min(this._retryDelay * 1.5, 10000);
  }

  /**
   * 立即重连一次（不等退避计时器）。
   *
   * 典型场景：页面先加载，rosbridge 是后来点「开始建图」才被拉起的。
   * 那时前端的重连间隔可能已经退到 10 秒，用户要干等。
   * 建图/定位启动成功后调一下，能立刻连上。
   */
  reconnectNow() {
    if (this.connected) return;
    if (this._retryTimer) {
      clearTimeout(this._retryTimer);
      this._retryTimer = null;
    }
    this._retryDelay = 1000;
    this.connect();
  }

  disconnect() {
    if (this._retryTimer) {
      clearTimeout(this._retryTimer);
      this._retryTimer = null;
    }
    if (this.ros) {
      const ros = this.ros;
      this.ros = null;
      try {
        ros.close();
      } catch {
        /* 忽略关闭异常 */
      }
    }
    this.connected = false;
    this.topics.clear();
  }

  /** 订阅一组话题。repeat 为 true 表示断开重连后自动恢复。 */
  subscribe(name, messageType, compression = "none") {
    this.topics.set(name, { messageType, compression });
    if (this.connected) this._makeTopic(name);
  }

  _resubscribe() {
    this.topics.forEach((_, name) => this._makeTopic(name));
  }

  _makeTopic(name) {
    if (!this.ros) return;
    const spec = this.topics.get(name);
    if (!spec) return;
    try {
      this.ros.unsubscribe(name);
    } catch {
      /* 未订阅时忽略 */
    }

    const topic = new window.ROSLIB.Topic({
      ros: this.ros,
      name,
      messageType: spec.messageType,
      compression: spec.compression,
    });

    topic.subscribe((message) => {
      if (name === "/cloud_registered" || name === "/cloud_registered_body") {
        const parsed = parsePointCloud2(message);
        this.onEvent("cloud", { topic: name, parsed });
        return;
      }
      this.onEvent("message", { topic: name, message });
    });
  }

  /** 订阅项目的静态地图与规划层，走 HTTP 而不是 rosbridge。 */
  static async fetchPcd(url) {
    const { parsePcd } = await import("./map3d.js");
    const response = await fetch(url, { cache: "no-store" });
    if (!response.ok) throw new Error(`读取地图失败（HTTP ${response.status}）`);
    const buffer = await response.arrayBuffer();
    return parsePcd(buffer);
  }
}

export { parsePointCloud2, poseToMatrix, multiplyMatrix, transformPoints };
