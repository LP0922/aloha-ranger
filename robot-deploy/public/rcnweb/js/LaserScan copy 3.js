var LaserScan = function (options) {
  var that = this;
  options = options || {};
  var ros = options.ros;
  var topic = options.topic || "/scan";
  var messageType = options.messageType || "sensor_msgs/LaserScan";

  this.rate = options.rate || 10;
  this.strokeSize = options.strokeSize || 1;
  this.strokeColor = options.strokeColor || createjs.Graphics.getRGB(200, 0, 0);
  this.scaleX = 1; // 默认缩放
  this.scaleY = 1;

  // 初始化变换参数
  this.currentX = 0;
  this.currentY = 0;
  this.currentRotation = 0;

  // 创建图形对象
  this.graphics = new createjs.Graphics();
  createjs.Shape.call(this, this.graphics);

  // 缓存雷达数据点
  this.pointCache = [];

  // 订阅 ROS 话题
  var rosTopic = new ROSLIB.Topic({
    ros: ros,
    name: topic,
    messageType: messageType,
  });

  var lastMessageTime = 0;

  rosTopic.subscribe(function (message) {
    var currentTime = new Date().getTime();
    if (currentTime - lastMessageTime < 1000 / 12 / that.rate) {
      return;
    }
    lastMessageTime = currentTime;

    // 更新点缓存
    that.pointCache = [];
    let angle = message.angle_min;
    for (let i = 0; i < message.ranges.length; i++) {
      let range = message.ranges[i];
      if (range < message.range_min || range > message.range_max) continue;

      // 计算原始坐标（未应用变换）
      // let x = range * Math.cos(angle);
      // let y = -range * Math.sin(angle);
      let x = (range * Math.cos(angle)) / that.scaleX;
      let y = (-range * Math.sin(angle)) / that.scaleY;
      that.pointCache.push({ x: x, y: y });
      angle += message.angle_increment;
    }

    // 立即触发重绘（如果已经有位置数据）
    that.drawPoints();
  });
};

// 继承自 CreateJS Shape
LaserScan.prototype = Object.create(createjs.Shape.prototype);
LaserScan.prototype.constructor = LaserScan;

// 设置变换并重绘
LaserScan.prototype.setTransform = function (x, y, scaleX, scaleY, rotation) {
  this.currentX = x;
  this.currentY = y;
  this.scaleX = scaleX;
  this.scaleY = scaleY;
  this.currentRotation = rotation;
  this.drawPoints();
};

// 绘制缓存点
LaserScan.prototype.drawPoints = function () {
  if (this.pointCache.length === 0) return;

  this.graphics
    .clear()
    .setStrokeStyle(this.strokeSize)
    .beginStroke(this.strokeColor);

  // 绘制所有缓存点（在局部坐标系）
  this.pointCache.forEach((point) => {
    this.graphics
      .beginFill(this.strokeColor)
      .drawCircle(point.x, point.y, 0.04);
  });

  // 应用全局变换
  this.x = this.currentX;
  this.y = this.currentY;
  this.rotation = this.currentRotation;
  this.scaleX = this.scaleX;
  this.scaleY = this.scaleY;
};
