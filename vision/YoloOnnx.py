import cv2
import numpy as np
import onnxruntime as ort
import time
import math
import os
import config

classes = {0: 'box', 1: 'paper', 2: 'bag'}

class Colors:
    """
    This class provides methods to work with the Ultralytics color palette, including converting hex color codes to
    RGB values.

    Attributes:
        palette (list of tuple): List of RGB color values.
        n (int): The number of colors in the palette.
        pose_palette (np.array): A specific color palette array with dtype np.uint8.
    """

    def __init__(self):
        """Initialize colors as hex = matplotlib.colors.TABLEAU_COLORS.values()."""
        hexs = ('FF3838', 'FF9D97', 'FF701F', 'FFB21D', 'CFD231', '48F90A', '92CC17', '3DDB86', '1A9334', '00D4BB',
                '2C99A8', '00C2FF', '344593', '6473FF', '0018EC', '8438FF', '520085', 'CB38FF', 'FF95C8', 'FF37C7')
        self.palette = [self.hex2rgb(f'#{c}') for c in hexs]
        self.n = len(self.palette)
        self.pose_palette = np.array([[255, 128, 0], [255, 153, 51], [255, 178, 102], [230, 230, 0], [255, 153, 255],
                                        [153, 204, 255], [255, 102, 255], [255, 51, 255], [102, 178, 255], [51, 153, 255],
                                        [255, 153, 153], [255, 102, 102], [255, 51, 51], [153, 255, 153], [102, 255, 102],
                                        [51, 255, 51], [0, 255, 0], [0, 0, 255], [255, 0, 0], [255, 255, 255]],
                                        dtype=np.uint8)

    def __call__(self, i, bgr=False):
        """Converts hex color codes to RGB values."""
        c = self.palette[int(i) % self.n]
        return (c[2], c[1], c[0]) if bgr else c

    @staticmethod
    def hex2rgb(h):
        """Converts hex color codes to RGB values (i.e. default PIL order)."""
        return tuple(int(h[1 + i:1 + i + 2], 16) for i in (0, 2, 4))


class YOLOv8Seg:
    """YOLOv8 segmentation model."""

    def __init__(self, onnx_model):
        """
        Initialization.

        Args:
            onnx_model (str): Path to the ONNX model.
        """

        # Build Ort session
        self.session = ort.InferenceSession(onnx_model,
                                            providers=['CUDAExecutionProvider', 'CPUExecutionProvider']
                                            if ort.get_device() == 'GPU' else ['CPUExecutionProvider'])

        # Numpy dtype: support both FP32 and FP16 onnx model
        self.ndtype = np.half if self.session.get_inputs()[0].type == 'tensor(float16)' else np.single

        # Get model width and height(YOLOv8-seg only has one input)
        self.model_height, self.model_width = [x.shape for x in self.session.get_inputs()][0][-2:]

        # Load COCO class names
        self.classes = classes

        # Create color palette
        self.color_palette = Colors()

    def __call__(self, im0, conf_threshold=0.4, iou_threshold=0.45, nm=32):
        """
        The whole pipeline: pre-process -> inference -> post-process.

        Args:
            im0 (Numpy.ndarray): original input image.
            conf_threshold (float): confidence threshold for filtering predictions.
            iou_threshold (float): iou threshold for NMS.
            nm (int): the number of masks.

        Returns:
            boxes (List): list of bounding boxes.
            segments (List): list of segments.
            masks (np.ndarray): [N, H, W], output masks.
        """

        # Pre-process
        im, ratio, (pad_w, pad_h) = self.preprocess(im0)

        # Ort inference
        preds = self.session.run(None, {self.session.get_inputs()[0].name: im})

        # Post-process
        boxes, segments, masks = self.postprocess(preds,
                                                    im0=im0,
                                                    ratio=ratio,
                                                    pad_w=pad_w,
                                                    pad_h=pad_h,
                                                    conf_threshold=conf_threshold,
                                                    iou_threshold=iou_threshold,
                                                    nm=nm)
        return boxes, segments, masks

    def preprocess(self, img):
        """
        Pre-processes the input image.

        Args:
            img (Numpy.ndarray): image about to be processed.

        Returns:
            img_process (Numpy.ndarray): image preprocessed for inference.
            ratio (tuple): width, height ratios in letterbox.
            pad_w (float): width padding in letterbox.
            pad_h (float): height padding in letterbox.
        """

        # Resize and pad input image using letterbox() (Borrowed from Ultralytics)
        shape = img.shape[:2]  # original image shape
        new_shape = (self.model_height, self.model_width)
        r = min(new_shape[0] / shape[0], new_shape[1] / shape[1])
        ratio = r, r
        new_unpad = int(round(shape[1] * r)), int(round(shape[0] * r))
        pad_w, pad_h = (new_shape[1] - new_unpad[0]) / 2, (new_shape[0] - new_unpad[1]) / 2  # wh padding
        if shape[::-1] != new_unpad:  # resize
            img = cv2.resize(img, new_unpad, interpolation=cv2.INTER_LINEAR)
        top, bottom = int(round(pad_h - 0.1)), int(round(pad_h + 0.1))
        left, right = int(round(pad_w - 0.1)), int(round(pad_w + 0.1))
        img = cv2.copyMakeBorder(img, top, bottom, left, right, cv2.BORDER_CONSTANT, value=(114, 114, 114))

        # Transforms: HWC to CHW -> BGR to RGB -> div(255) -> contiguous -> add axis(optional)
        img = np.ascontiguousarray(np.einsum('HWC->CHW', img)[::-1], dtype=self.ndtype) / 255.0
        img_process = img[None] if len(img.shape) == 3 else img
        return img_process, ratio, (pad_w, pad_h)

    def postprocess(self, preds, im0, ratio, pad_w, pad_h, conf_threshold, iou_threshold, nm=32):
        """
        Post-process the prediction.

        Args:
            preds (Numpy.ndarray): predictions come from ort.session.run().
            im0 (Numpy.ndarray): [h, w, c] original input image.
            ratio (tuple): width, height ratios in letterbox.
            pad_w (float): width padding in letterbox.
            pad_h (float): height padding in letterbox.
            conf_threshold (float): conf threshold.
            iou_threshold (float): iou threshold.
            nm (int): the number of masks.

        Returns:
            boxes (List): list of bounding boxes.
            segments (List): list of segments.
            masks (np.ndarray): [N, H, W], output masks.
        """
        x, protos = preds[0], preds[1]  # Two outputs: predictions and protos

        # Transpose the first output: (Batch_size, xywh_conf_cls_nm, Num_anchors) -> (Batch_size, Num_anchors, xywh_conf_cls_nm)
        x = np.einsum('bcn->bnc', x)

        # Predictions filtering by conf-threshold
        x = x[np.amax(x[..., 4:-nm], axis=-1) > conf_threshold]

        # Create a new matrix which merge these(box, score, cls, nm) into one
        # For more details about `numpy.c_()`: https://numpy.org/doc/1.26/reference/generated/numpy.c_.html
        x = np.c_[x[..., :4], np.amax(x[..., 4:-nm], axis=-1), np.argmax(x[..., 4:-nm], axis=-1), x[..., -nm:]]
        # NMS filtering
        x = x[cv2.dnn.NMSBoxes(x[:, :4], x[:, 4], conf_threshold, iou_threshold)]

        # Decode and return
        if len(x) > 0:

            # Bounding boxes format change: cxcywh -> xyxy
            x[..., [0, 1]] -= x[..., [2, 3]] / 2
            x[..., [2, 3]] += x[..., [0, 1]]

            # Rescales bounding boxes from model shape(model_height, model_width) to the shape of original image
            x[..., :4] -= [pad_w, pad_h, pad_w, pad_h]
            x[..., :4] /= min(ratio)

            # Bounding boxes boundary clamp
            x[..., [0, 2]] = x[:, [0, 2]].clip(0, im0.shape[1])
            x[..., [1, 3]] = x[:, [1, 3]].clip(0, im0.shape[0])

            # Process masks
            masks = self.process_mask(protos[0], x[:, 6:], x[:, :4], im0.shape)

            # Masks -> Segments(contours)
            segments = self.masks2segments(masks)
            return x[..., :6], segments, masks  # boxes, segments, masks
        else:
            return [], [], []

    @staticmethod
    def masks2segments(masks):
        """
        It takes a list of masks(n,h,w) and returns a list of segments(n,xy)
        Args:
            masks (numpy.ndarray): the output of the model, which is a tensor of shape (batch_size, 160, 160).

        Returns:
            segments (List): list of segment masks.
        """
        segments = []
        for x in masks.astype('uint8'):
            c = cv2.findContours(x, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0]  # CHAIN_APPROX_SIMPLE
            if c:
                c = np.array(c[np.array([len(x) for x in c]).argmax()]).reshape(-1, 2)
            else:
                c = np.zeros((0, 2))  # no segments found
            segments.append(c.astype('float32'))
        return segments

    @staticmethod
    def crop_mask(masks, boxes):
        """
        It takes a mask and a bounding box, and returns a mask that is cropped to the bounding box.
        Args:
            masks (Numpy.ndarray): [n, h, w] tensor of masks.
            boxes (Numpy.ndarray): [n, 4] tensor of bbox coordinates in relative point form.

        Returns:
            (Numpy.ndarray): The masks are being cropped to the bounding box.
        """
        n, h, w = masks.shape
        x1, y1, x2, y2 = np.split(boxes[:, :, None], 4, 1)
        r = np.arange(w, dtype=x1.dtype)[None, None, :]
        c = np.arange(h, dtype=x1.dtype)[None, :, None]
        return masks * ((r >= x1) * (r < x2) * (c >= y1) * (c < y2))

    def process_mask(self, protos, masks_in, bboxes, im0_shape):
        """
        Takes the output of the mask head, and applies the mask to the bounding boxes. This produces masks of higher quality
        but is slower.
        Args:
            protos (numpy.ndarray): [mask_dim, mask_h, mask_w].
            masks_in (numpy.ndarray): [n, mask_dim], n is number of masks after nms.
            bboxes (numpy.ndarray): bboxes re-scaled to original image shape.
            im0_shape (tuple): the size of the input image (h,w,c).

        Returns:
            (numpy.ndarray): The upsampled masks.
        """
        c, mh, mw = protos.shape
        masks = np.matmul(masks_in, protos.reshape((c, -1))).reshape((-1, mh, mw)).transpose(1, 2, 0)  # HWN
        masks = np.ascontiguousarray(masks)
        masks = self.scale_mask(masks, im0_shape)  # re-scale mask from P3 shape to original input image shape
        masks = np.einsum('HWN -> NHW', masks)  # HWN -> NHW
        masks = self.crop_mask(masks, bboxes)
        return np.greater(masks, 0.5)

    @staticmethod
    def scale_mask(masks, im0_shape, ratio_pad=None):
        """
        Takes a mask, and resizes it to the original image size.
        Args:
            masks (np.ndarray): resized and padded masks/images, [h, w, num]/[h, w, 3].
            im0_shape (tuple): the original image shape.
            ratio_pad (tuple): the ratio of the padding to the original image.

        Returns:
            masks (np.ndarray): The masks that are being returned.
        """
        im1_shape = masks.shape[:2]
        if ratio_pad is None:  # calculate from im0_shape
            gain = min(im1_shape[0] / im0_shape[0], im1_shape[1] / im0_shape[1])  # gain  = old / new
            pad = (im1_shape[1] - im0_shape[1] * gain) / 2, (im1_shape[0] - im0_shape[0] * gain) / 2  # wh padding
        else:
            pad = ratio_pad[1]

        # Calculate tlbr of mask
        top, left = int(round(pad[1] - 0.1)), int(round(pad[0] - 0.1))  # y, x
        bottom, right = int(round(im1_shape[0] - pad[1] + 0.1)), int(round(im1_shape[1] - pad[0] + 0.1))
        if len(masks.shape) < 2:
            raise ValueError(f'"len of masks shape" should be 2 or 3, but got {len(masks.shape)}')
        masks = masks[top:bottom, left:right]
        masks = cv2.resize(masks, (im0_shape[1], im0_shape[0]),
                            interpolation=cv2.INTER_LINEAR)  # INTER_CUBIC would be better
        if len(masks.shape) == 2:
            masks = masks[:, :, None]
        return masks
    def point_to_line_distance_simple(self, point, 
                                 line_start, 
                                 line_end) -> int:
        """
        简化的点到直线距离计算（不计算垂足）。
        
        Args:
            point: 点坐标 (x, y)
            line_start: 直线起点 (x1, y1)
            line_end: 直线终点 (x2, y2)
        
        Returns:
            float: 点到直线的距离
        
        算法复杂度: O(1)
        硬件需求: CPU运算，无GPU要求
        内存需求: 常数级
        """
        x0, y0 = point
        x1, y1 = line_start
        x2, y2 = line_end
        
        # 使用向量叉积计算面积
        # 向量AB和AP的叉积的绝对值 = 平行四边形面积
        cross_product = abs((x2 - x1) * (y1 - y0) - (x1 - x0) * (y2 - y1))
        
        # 计算AB的长度
        ab_length = math.sqrt((x2 - x1)**2 + (y2 - y1)**2)
        
        if ab_length == 0:
            return int(math.sqrt((x0 - x1)**2 + (y0 - y1)**2))
        
        # 点到直线的距离 = 平行四边形面积 / 底边长度
        return int(cross_product / ab_length)
    
    def _calculate_rect_box_angle_safe(self, rect):
        """
        安全计算矩形角度
        
        Args:
            rect: OpenCV minAreaRect 结果
        
        Returns:
            float: 规范化的角度值
        """
        try:
            angle = rect[2]
            width = rect[1][0]
            height = rect[1][1]
            
            if width < height:
                angle += 90
                
            if angle < -90:
                angle += 180
            elif angle > 90:
                angle -= 180
                
            return angle
        except Exception as e:
            config.log.logger.error(f"Error calculating rect box angle: {e}")
            return 0

    
    def _calculate_square_box_angle(self, segment: np.ndarray, 
                                im: np.ndarray, angle1: float, angle2: float,center,longL,shotL) -> float:
        """
        计算正方形纸箱的角度，通过检测翻页直线方向。
        
        算法原理：
        1. 在纸箱区域内进行霍夫直线检测
        2. 选择与水平/垂直方向偏差最小的直线
        3. 计算直线角度作为纸箱角度
        
        Args:
            segment: 分割掩码点集
            im: 原始图像（用于调试绘制）
        
        Returns:
            float: 角度值（-90到90度）
        """
        try:
            img_h, img_w = im.shape[:2]
            # 1. 安全创建掩码
            mask = np.zeros((img_h, img_w), dtype=np.uint8)
            
            # 检查segment是否有效
            if segment is None or len(segment) < 3:
                rect = cv2.minAreaRect(segment)
                return self._calculate_rect_box_angle_safe(rect), False
            
            # 确保segment是正确的格式
            segment_clean = segment.copy()
            
            # 裁剪到图像边界
            segment_clean[:, 0] = np.clip(segment_clean[:, 0], 0, img_w-1)
            segment_clean[:, 1] = np.clip(segment_clean[:, 1], 0, img_h-1)
            
            # 重塑为OpenCV期望的格式
            if len(segment_clean.shape) == 2 and segment_clean.shape[1] == 2:
                # 转换为 [1, N, 2] 格式
                fill_segment = segment_clean.reshape(1, -1, 2).astype(np.int32)
                
                # 检查点是否构成有效多边形
                if len(fill_segment[0]) >= 3:
                    cv2.fillPoly(mask, [fill_segment.astype(np.int32)], 255)
                else:
                    config.log.logger.warning("无效的多边形点数")
                    if abs(angle1)<= 45:
                        if angle1 >=0 :
                            angle1 = -90 + angle1
                        else:
                            angle1 = 90 + angle1
                    return angle1
            else:
                config.log.logger.warning(f"Segment格式不正确: {segment_clean.shape}")
                if abs(angle1)<= 45:
                    if angle1 >=0 :
                        angle1 = -90 + angle1
                    else:
                        angle1 = 90 + angle1
                return angle1
            
            # 2. 在纸箱区域内提取边缘
            #ret, binary = cv2.threshold(masked_gray, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
            im_blur = cv2.GaussianBlur(im, (3, 3), 0)
            if len(im.shape) == 3:
                gray = cv2.cvtColor(im_blur, cv2.COLOR_BGR2GRAY)
            else:
                gray = im
            
            # 应用掩码
            masked_gray = cv2.bitwise_and(gray, gray, mask=mask)
            
            # 检查是否有有效区域
            if cv2.countNonZero(masked_gray) < 100:  # 最小有效区域
                rect = cv2.minAreaRect(segment)
                return self._calculate_rect_box_angle_safe(rect), False
            #cv2.imshow("masked_gray", masked_gray)
            #cv2.waitKey(1)
            # 3. 自适应阈值
            
            #blur1 = cv2.blur(gray1, (3, 3))#矩阵维度3*3
            clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(4,4))
            contrast = clahe.apply(masked_gray)   

            v2 = cv2.Canny(contrast,20,80)#minval、maxval的值
            #v3 = cv2.Canny(blur1,20,80)
            kernel = np.ones((2, 2), dtype=np.uint8)
            binary = cv2.dilate(v2, kernel, 1)

            # binary = cv2.adaptiveThreshold(masked_gray, 255, 
            #                             cv2.ADAPTIVE_THRESH_GAUSSIAN_C,
            #                             cv2.THRESH_BINARY_INV, 11, 2)
            #cv2.imshow("binary-adaptiveThreshold", binary)
            #cv2.waitKey(1)
            # 4. 形态学操作
            # kernel = np.ones((3, 3), np.uint8)
            # binary = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, kernel)
            # binary = cv2.morphologyEx(binary, cv2.MORPH_OPEN, kernel)
            #cv2.imshow("binary-dilate", binary)
            #cv2.waitKey(1)
            # 5. 霍夫直线检测
            lines = cv2.HoughLinesP(binary, 
                                rho=1,
                                theta=np.pi/180,
                                threshold=20,
                                minLineLength=int(longL/3),
                                maxLineGap=int(longL/6))
            
            angles1 = []
            angles2 = []
            
            if lines is not None:
                for line in lines:
                    x1, y1, x2, y2 = line[0]
                    
                    # 计算直线角度
                    angle = np.degrees(np.arctan2(y2 - y1, x2 - x1))
                    
                    # 限制角度到[-90, 90]范围
                    if angle > 90:
                        angle -= 180
                    elif angle < -90:
                        angle += 180
                    if self.point_to_line_distance_simple(center,(x1, y1), (x2, y2)) >= shotL/4:
                        continue
                    
                    # 只考虑接近水平或垂直的直线
                    if abs(angle-angle1) < 10:
                        cv2.line(im, (x1, y1), (x2, y2), (0, 255, 0), 1)
                        angles1.append(angle)
                    elif abs(angle-angle2) < 10:
                        cv2.line(im, (x1, y1), (x2, y2), (0, 255, 0), 1)
                        angles2.append(angle)

            if len(angles1) == 0 and len(angles2) == 0:
                if abs(angle1)<= 45:
                    if angle1 >=0 :
                        angle1 = -90 + angle1
                    else:
                        angle1 = 90 + angle1
                return angle1
            else:
                if len(angles1) > len(angles2):
                    return angle1
                else:
                    return angle2
            
        except Exception as e:
            config.log.logger.error(f"Error calculating square box angle: {e}")

            if abs(angle1)<= 45:
                if angle1 >=0 :
                    angle1 = -90 + angle1
                else:
                    angle1 = 90 + angle1
            return angle1
            
    
    def _draw_annotations(self, im, box, conf, cls_, segment, center, angle, x, y, z):
        """
        绘制标注信息到图像上
        
        Args:
            im: 原始图像
            box: 边界框坐标
            conf: 置信度
            cls_: 类别索引
            segment: 分割掩码
            center: 中心点坐标
            angle: 角度值
            x, y, z: 3D坐标
            
        Returns:
            None
        """
        # 绘制轮廓和填充掩码
        cv2.polylines(im, np.int32([segment]), True, (255, 255, 255), 2)  # 白色边界
        
        # 绘制中心点
        cv2.circle(im, center, 3, (0, 255, 0), -1)
        
        # 绘制中心点坐标文本
        center_text_x = f"x: {center[0]}"
        center_text_y = f"y: {center[1]}"
        cv2.putText(im, center_text_x, (int(center[0]) + 5, int(center[1])-20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 2)
        cv2.putText(im, center_text_y, (int(center[0]) + 5, int(center[1])- 5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 2)
        
        # 绘制角度文本
        angle_text = f"Angle:{angle:.2f}"
        cv2.putText(im, angle_text, (int(box[0]), int(box[1])-10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 2)
        
        # 绘制3D坐标文本
        if x is not None and y is not None and z is not None:
            cv2.putText(im, f"x:{x} y:{y} z:{z}", (int(center[0]) - 90, int(center[1])+15), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 0), 2)
    
    def _calculate_box_properties(self, segment):
        """
        计算边界框属性
        
        Args:
            segment: 分割掩码点集
            
        Returns:
            tuple: (rect, width, height, shot_edge, long_edge, angle, angle2, minbox, center)
        """
        rect = cv2.minAreaRect(np.array(segment))
        width = rect[1][0]
        height = rect[1][1]
        shot_edge = min(width, height)
        long_edge = max(width, height)
        
        # 计算角度
        if abs(width/height - 1) <= 0.2:
            angle = rect[2]  # 长边水平
        else:
            if width > height:
                angle = rect[2]
            else:
                angle = rect[2] - 90
        
        # 将角度转换到 [-90, 90] 范围内
        if angle < -90:
            angle += 90
        
        # 计算第二个角度
        if angle >=0:
            angle2 = -90 + angle
        else:
            angle2 = 90 + angle
        
        # 获取矩形的四个顶点和中心点
        minbox = cv2.boxPoints(rect)
        minbox = np.int32(minbox)
        center = (int(rect[0][0]), int(rect[0][1]))
        
        return rect, width, height, shot_edge, long_edge, angle, angle2, minbox, center
    
    def draw_and_visualize(self, im, bboxes, segments, depthimg, depth_calib_intr, vis=True, save=False , xyz_range = None):
        """
        Draw and visualize results.

        Args:
            im (np.ndarray): original image, shape [h, w, c].
            bboxes (numpy.ndarray): [n, 4], n is number of bboxes.
            segments (List): list of segment masks.
            vis (bool): imshow using OpenCV.
            save (bool): save image annotated.

        Returns:
            None
        """
        try:
            result = []
            # Draw rectangles and polygons
            im_canvas = im.copy()
            for (*box, conf, cls_), segment in zip(bboxes, segments):
                # draw contour and fill mask
                cv2.polylines(im, np.int32([segment]), True, (255, 255, 255), 2)  # white borderline
                cv2.fillPoly(im_canvas, np.int32([segment]), self.color_palette(int(cls_), bgr=True))
            
                # Use helper function to calculate box properties
                rect, width, height, shot_edge, long_edge, angle, angle2, minbox, center = self._calculate_box_properties(segment)
                config.log.logger.info("Box dimensions: width: %s, height: %s, angle: %s", width, height, angle)
                config.log.logger.info("Box angles: angle: %s, angle2: %s", angle, angle2)
                
                # Calculate square box angle
                angle = self._calculate_square_box_angle(segment, im, angle, angle2, center, long_edge, shot_edge)
                config.log.logger.info("Final box angle: %s", angle)
                
                # 计算短边中点
                midpoint1 = ((minbox[0][0] + minbox[1][0]) // 2, (minbox[0][1] + minbox[1][1]) // 2)
                midpoint2 = ((minbox[2][0] + minbox[3][0]) // 2, (minbox[2][1] + minbox[3][1]) // 2)
                midpoint3 = ((minbox[0][0] + minbox[3][0]) // 2, (minbox[0][1] + minbox[3][1]) // 2)
                midpoint4 = ((minbox[2][0] + minbox[1][0]) // 2, (minbox[2][1] + minbox[1][1]) // 2)
                config.log.logger.debug("Midpoints: midpoint1: %s, midpoint2: %s", midpoint1, midpoint2)
                
                # 绘制连接短边中点的线段
                cv2.line(im, midpoint1, midpoint2, (125, 0, 0), 1)
                cv2.line(im, midpoint3, midpoint4, (125, 0, 0), 1)
                
                # Get depth information
                if xyz_range is not None:
                    x_min, x_max, y_min, y_max, z_min, z_max = xyz_range
                    x, y, z = self.get_point(center[0], center[1], depthimg, depth_calib_intr, z_range=[z_min, z_max])
                else:
                    x, y, z = self.get_point(center[0], center[1], depthimg, depth_calib_intr)
                
                # Draw annotations using helper function
                self._draw_annotations(im, box, conf, cls_, segment, center, angle, x, y, z)
                
                if x is None or y is None or z is None:
                    config.log.logger.warning("No depth information available")
                    continue
                
                config.log.logger.info("3D coordinates: x: %s y: %s z: %s", x, y, z)
                
                # Check if coordinates are within range
                if xyz_range is not None:
                    x_min, x_max, y_min, y_max, z_min, z_max = xyz_range
                    if x_min <= x <= x_max and y_min <= y <= y_max and z_min <= z_max:
                        result.append([x, y, z, angle, int(center[0]), int(center[1]), int(shot_edge), int(long_edge)])
                else:
                    result.append([x, y, z, angle, int(center[0]), int(center[1]), int(shot_edge), int(long_edge)])
                
                config.log.logger.debug("Processing completed for current box")

            # Mix image
            im = cv2.addWeighted(im_canvas, 0.3, im, 0.9, 0)
            return im,result
        except Exception as e:            
            config.log.logger.error("Error task_box_process_yolo: %s", e)
            return im, None
    def get_depthimg(self):
        depth_image = cv2.imread('depth.png', cv2.IMREAD_UNCHANGED)
        depth_data = np.asanyarray(depth_image)
        return depth_data
    
    def get_point(self, px, py, depthimg, depth_calib_intr,z_range = [600, 3000]):
        depth = self.regional_depth_get(depthimg,[[px-10, py-10], [px+10, py+10]], [z_range[0], z_range[1]])
        if depth is None:
            return [None,None,None]
        return self.depth2xyz(px, py, depth, depth_calib_intr)
    def regional_depth_get(self, depthImg, roi, depthRange):
        try:
            depthRoi = depthImg[roi[0][1]:roi[1][1], roi[0][0]:roi[1][0]]
            depthMask = (depthRoi > depthRange[0]) & (depthRoi < depthRange[1])
            depthRoiScaled = depthRoi[depthMask] * 1
            depthList = np.array(depthRoiScaled)
            listLength = len(depthList)
            sortDepthList = np.sort(depthList)[int(listLength * 0.1):int(listLength * 0.3)]
            if math.isnan(np.mean(sortDepthList)):
                return None
            else:
                #std = np.std(depthList, ddof=1)
                return int(np.mean(sortDepthList))
        except:
            return None
    def depth2xyz(self, px, py, depth, depth_calib_intr):
        cx = depth_calib_intr[2]#663.191772
        cy = depth_calib_intr[5]#494.933533
        fx = depth_calib_intr[0]#1044.018799
        fy = depth_calib_intr[4]#1044.018799
        z = int(depth)
        x = int((px - cx) * z / fx)
        y = int((py - cy) * z / fy)
        result = [x, y, z]
        return result
