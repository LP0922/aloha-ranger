/*
 * @Author: Mr_Yao 2316718372@qq.com
 * @Date: 2022-03-30 12:12:02
 * @LastEditors: Mr_Yao 2316718372@qq.com
 * @LastEditTime: 2025-03-20 10:42:01
 * @FilePath: /robots_smart_hub/public/js/LaserScan.js
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
var LaserScan = function (options) {
  var that = this;
  options = options || {};
  var ros = options.ros;
  var topic = options.topic || "/scan";
  var messageType = options.messageType || "sensor_msgs/LaserScan";

  this.rate = options.rate || 10;
  this.strokeSize = options.strokeSize || 1;
  this.strokeColor = options.strokeColor || createjs.Graphics.getRGB(200, 0, 0);

  // 创建图形绘制对象
  this.graphics = new createjs.Graphics();

  // 创建图形对象
  createjs.Shape.call(this, this.graphics);

  // 用于缓存前几帧的绘制点
  this.pointCache = [];

  // 订阅指定的 ROS 话题
  var rosTopic = new ROSLIB.Topic({
    ros: ros,
    name: topic,
    messageType,
    // throttle_rate: 5000,
  });

  var lastmessagetime = 0;

  rosTopic.subscribe(function (message) {
    var currentTime = new Date();
    if (currentTime - lastmessagetime < 1000 / 12 / that.rate) {
      return;
    }

    lastmessagetime = currentTime;

    // 在更新前清除之前的绘制
    that.graphics.clear();

    let range_min = message.range_min;
    let range_max = message.range_max;
    let angle = message.angle_min;
    let angle_increment = message.angle_increment;

    // 设置绘制参数
    that.graphics.setStrokeStyle(that.strokeSize, 0, 0, 10, true);
    that.graphics.beginStroke(that.strokeColor);

    // 遍历激光数据并绘制
    for (let i = 0; i < message.ranges.length; i++, angle += angle_increment) {
      let range = message.ranges[i];
      if (range < range_min || range > range_max) {
        continue;
      }

      let x = (range * Math.cos(angle)) / that.scaleX;
      let y = (-range * Math.sin(angle)) / that.scaleY;

      // 缓存绘制点
      that.pointCache[i] = { x: x, y: y };

      // 在绘制点处绘制圆
      that.graphics.beginFill(that.strokeColor).drawCircle(x, y, 0.04);
      // 需要旋转90度
      // that.setTransform(x, y, 1, 1, 90);
    }
    // 完成绘制
    that.graphics.endStroke();
    // 旋转整个图形90度
    // that.setTransform(0, 0, 1, 1, Math.PI / 2);
  });
};

LaserScan.prototype.__proto__ = createjs.Shape.prototype;
