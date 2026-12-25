import cv2
import numpy as np

def hsv_segmentation_interactive(img_path):
    # 读取图像并转换颜色空间
    img = cv2.imread(img_path)
    if img is None:
        print("Error: 图像读取失败")
        return
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    
    # 创建交互窗口
    cv2.namedWindow("HSV分割调试器", cv2.WINDOW_AUTOSIZE)
    
    # 初始化滑动条默认值（H:0-179, S/V:0-255）
    cv2.createTrackbar('HMin', 'HSV分割调试器', 0, 179, lambda x: None)
    cv2.createTrackbar('HMax', 'HSV分割调试器', 179, 179, lambda x: None)
    cv2.createTrackbar('SMin', 'HSV分割调试器', 0, 255, lambda x: None)
    cv2.createTrackbar('SMax', 'HSV分割调试器', 255, 255, lambda x: None)
    cv2.createTrackbar('VMin', 'HSV分割调试器', 0, 255, lambda x: None)
    cv2.createTrackbar('VMax', 'HSV分割调试器', 255, 255, lambda x: None)

    while True:
        # 获取滑动条当前值
        h_min = cv2.getTrackbarPos('HMin', 'HSV分割调试器')
        h_max = cv2.getTrackbarPos('HMax', 'HSV分割调试器')
        s_min = cv2.getTrackbarPos('SMin', 'HSV分割调试器')
        s_max = cv2.getTrackbarPos('SMax', 'HSV分割调试器')
        v_min = cv2.getTrackbarPos('VMin', 'HSV分割调试器')
        v_max = cv2.getTrackbarPos('VMax', 'HSV分割调试器')

        # 构建HSV区间阈值
        lower = np.array([h_min, s_min, v_min])
        upper = np.array([h_max, s_max, v_max])
        
        # 生成掩膜并去噪
        mask = cv2.inRange(hsv, lower, upper)
        mask = cv2.medianBlur(mask, 5)  # 中值滤波去噪
        
        # 应用掩膜显示分割结果
        result = cv2.bitwise_and(img, img, mask=mask)
        
        # 显示三视图对比
        cv2.imshow('原图', img)
        cv2.imshow('HSV掩膜', mask)
        cv2.imshow('分割结果', result)
        
        # 按Q退出
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break
            
    cv2.destroyAllWindows()

# 使用示例
hsv_segmentation_interactive("./img/cameraDC1_rgb_20260203_173833.png")




# import cv2
# import numpy as np

# def locate_white_object(image_path):
#     """识别黑白抽象图像中白色物体的关键坐标"""
#     # 读取图像并强化对比度
#     img = cv2.imread(image_path, cv2.IMREAD_GRAYSCALE)
#     img = cv2.normalize(img, None, 0, 255, cv2.NORM_MINMAX)  # 增强对比度
    
#     # 二值化处理（适应可能的灰度过渡）
#     _, binary = cv2.threshold(img, 200, 255, cv2.THRESH_BINARY)  # 高阈值确保仅捕获最亮区域
#     kernel = np.ones((3,3), np.uint8)
#     binary = cv2.dilate(binary, kernel, iterations=1)
#     # 精准轮廓检测
#     contours, _ = cv2.findContours(binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
#     if not contours:
#         print("未检测到有效白色区域")
#         return
    
#     # 选择面积最大轮廓
#     main_contour = max(contours, key=cv2.contourArea)


#     # 计算几何中心（质心）
#     M = cv2.moments(main_contour)
#     if M["m00"] == 0:
#         print("无法计算几何中心")
#         return
#    # 可视化增强
#     display = img.copy()
#     centroid = (int(M["m10"]/M["m00"]), int(M["m01"]/M["m00"]))
#     cx, cy = centroid
#     tolerance = 5
#     # 高效点筛选 (使用布尔索引代替循环)
#     contour_points = main_contour.squeeze()
#     x_match = (contour_points[:,0] >= cx - tolerance) & (contour_points[:,0] <= cx + tolerance)
#     aligned_points = contour_points[x_match]
#     max_y = np.max(aligned_points[:, 1])
#     min_y = np.min(aligned_points[:, 1])
#     print(aligned_points)
#     print(f"Top: {min_y}, Bottom: {max_y} cx:{cx} cy:{cy}")


#     # # 绘制容差参考线 (半透明绿色)
#     # overlay = display.copy()
#     # cv2.line(overlay, (cx-tolerance,0), (cx-tolerance,img.shape[0]), (0,255,0,50), 1)
#     # cv2.line(overlay, (cx+tolerance,0), (cx+tolerance,img.shape[0]), (0,255,0,50), 1)
#     # display = cv2.addWeighted(overlay, 0.3, display, 0.7, 0)
    
#     # 信息标注
#     cv2.putText(display, f"Vertical Alignment Points: {len(aligned_points)}", (10,30),
#                 cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0,255,255), 1)
#     def calculate_bottom_center(contour):
#         contour_points = contour.squeeze()
#         max_y = contour_points[:,1].max()
#         same_y_points = contour_points[contour_points[:,1] == max_y]
#         left_x = same_y_points[:,0].min()
#         right_x = same_y_points[:,0].max()
#         return ((left_x + right_x)//2, max_y)
    
#     bottom_center = calculate_bottom_center(main_contour)
#     # # 计算下边缘中心点（兼容不规则形状）
#     # contour_points = main_contour.squeeze()
#     # max_y = contour_points[:,1].max()
#     # bottom_points = contour_points[contour_points[:,1] == max_y]
#     # bottom_center = (int(bottom_points[:,0].mean()), max_y)
    
#     # 可视化标记
#     visual = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
#     cv2.drawContours(visual, [main_contour], -1, (0,255,0), 2)       # 轮廓线
#     cv2.circle(visual, centroid, 7, (0,0,255), -1)                  # 红色质心
#     cv2.circle(visual, bottom_center, 7, (255,0,0), -1)            # 蓝色下边缘中心
#     # 绘制匹配点 (青色)
#     for (x,y) in aligned_points:
#         cv2.circle(visual, (x,y), 4, (255,0,0), -1)
#     # 坐标标注
#     cv2.putText(visual, f"Centroid: {centroid}", (10,30), 
#                 cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255,255,255), 2)
#     cv2.putText(visual, f"Bottom Center: {bottom_center}", (10,70), 
#                 cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255,255,255), 2)
#     cv2.imshow("Geometric Analysis", display)
#     cv2.imshow("Analysis Result", visual)
#     cv2.waitKey(0)
#     cv2.destroyAllWindows()

# # 使用示例
# locate_white_object("abstract_art.png")