"""
SamPathPlanning - ROS2 适配版本
基于 SAM2 分割和注意力机制的超声扫描路径规划系统
支持 numpy 数组输入和 ROS2 集成

模块结构:
├── attention_path_ros2.py     # 本文件：ROS2适配的主流程
├── attention_computation.py   # 注意力热力图计算
├── pointcloud_processing.py   # 点云生成与处理
├── path_generation.py         # 路径生成算法
├── path_optimization.py       # 路径优化与插值
├── local_coordinate.py        # 局部坐标系计算
├── visualization.py           # 可视化功能
└── utils.py                   # 工具函数
"""
import os
import sys
import cv2
import numpy as np
import threading

# 导入自定义模块（使用相对导入）
from .attention_computation import (
    compute_internal_attention_from_masked_pc,
    visualize_internal_attention,
    GeometricPhysicalAttention,
    AdvancedGeometricAttention,
    AnisotropicAttentionSystem,
    PhysicsAttentionV3
)
from . import attention_computation
from .pointcloud_processing import PointCloudProcessor
from .path_generation import PathGenerator
from .path_optimization import PathOptimizer
from .local_coordinate import LocalCoordinateCalculator
from .visualization import PathVisualizer
from .sam_segmentation import SamSegmenter, select_interactive_mask
from .scan_settings import ScanSettings
from .utils import preprocess_depth
from . import AttentionPathOptimizer

# 默认参数
default_InterPoins = 5  # 两两 插值点数
default_scan = 'Long'  # Long Short 长为扫查
default_spacing = 10  # 步进间隔 10


def extract_masked_roi(original_image, mask, background_color=(0, 0, 0)):
    """
    根据掩码提取感兴趣区域 (ROI)，将非掩码区域设置为指定背景色（默认为黑色）。
    
    参数:
        original_image (np.ndarray): 输入的原始彩色图像 (BGR 格式)。
        mask (np.ndarray): 掩码图像。
            - 可以是布尔数组 (True/False)
            - 可以是浮点数数组 (0.0-1.0)
            - 可以是 uint8 数组 (0-255)
        background_color (tuple): 背景颜色，默认为黑色 (0, 0, 0)。格式为 (B, G, R)。
    
    返回:
        np.ndarray: 处理后的图像，掩码区域保留原色，其他区域为背景色。
    """
    # 1. 创建图像的副本，避免修改原图
    if len(original_image.shape) == 2:
        # 如果输入是灰度图，先转为 BGR 以便统一处理
        result = cv2.cvtColor(original_image, cv2.COLOR_GRAY2BGR)
    else:
        result = original_image.copy()
    
    # 2. 标准化掩码为 uint8 格式 (0 或 255)
    if mask.dtype == bool:
        mask_uint8 = (mask * 255).astype(np.uint8)
    elif mask.dtype == np.float32 or mask.dtype == np.float64:
        # 假设浮点数范围是 0.0-1.0
        if mask.max() <= 1.0:
            mask_uint8 = (mask * 255).astype(np.uint8)
        else:
            # 如果已经是 0-255 的浮点数
            mask_uint8 = np.clip(mask, 0, 255).astype(np.uint8)
    else:
        # 已经是 uint8，确保二值化 (防止有中间值)
        _, mask_uint8 = cv2.threshold(mask, 127, 255, cv2.THRESH_BINARY)

    # 3. 确保掩码尺寸与图像一致
    h, w = result.shape[:2]
    if mask_uint8.shape != (h, w):
        print(f"⚠️ 掩码尺寸 {mask_uint8.shape} 与图像尺寸 {(h, w)} 不匹配，正在调整...")
        mask_uint8 = cv2.resize(mask_uint8, (w, h), interpolation=cv2.INTER_NEAREST)

    # 4. 创建背景色画布
    if len(result.shape) == 3:
        mask_3ch = cv2.merge([mask_uint8, mask_uint8, mask_uint8])
        
        # 计算反向掩码 (背景区域)
        inv_mask_3ch = cv2.bitwise_not(mask_3ch)
        
        # 创建纯背景色图像
        background = np.full_like(result, background_color)
        
        # 融合：结果 = (原图 & 掩码) + (背景 & 反掩码)
        foreground_part = cv2.bitwise_and(result, result, mask=mask_uint8)
        background_part = cv2.bitwise_and(background, background, mask=cv2.bitwise_not(mask_uint8))
        
        final_result = cv2.add(foreground_part, background_part)
        
    else:
        # 如果是单通道意外情况
        final_result = result
        final_result[mask_uint8 == 0] = background_color[0]

    return final_result


class InteractiveSegmentationROS2:
    """ROS2 适配的交互式分割与路径规划主类"""
    
    def __init__(self, depth_path=None, depth_array=None, fx=578.62, 
                 fy=578.62, cx=321.15, cy=242.26,
                 model_path=None, image_horizontally_flipped=False, *,
                 sam_device='auto', sam_confidence=0.25):
        self.segmenter = SamSegmenter(model_path, device=sam_device, confidence=sam_confidence)
        self.interpolation_points = ScanSettings.interpolation_points
        self.alternate_interpolation_points = ScanSettings.alternate_interpolation_points
        self.click_point = None
        self.current_mask = None
        self.mask_quality_report = None
        self.original_image = None
        self.interactive_cancelled = False
        self.shrink_factor = -1
        self.safety_margin_mm = 10.0
        self.min_mask_area_ratio = 0.0005
        self.max_mask_area_ratio = 0.95
        self.min_depth_valid_ratio = 0.5

        # 相机内参
        self.fx = fx
        self.fy = fy
        self.cx = cx
        self.cy = cy
        self.image_horizontally_flipped = image_horizontally_flipped
        
        # 点云相关
        self.pointcloud = None
        self.pointcloud_colors = None
        self.normals = None
        self.pixel_to_index = None
        self.scan_points_3d = None
        self.scan_Points = None
        self.scan_normals = None
        self.scan_points = None
        self.PathPoint = None
        self.local_frames = None
        self.scan_orig_indices = None
        
        # 注意力相关
        self.maskroi = None
        self.use_attention_density = True
        self.use_path_smoothing = False
        self.attention_map = None
        
        self.depth_map = None
        self.raw_depth_mm = None
        self.depth_valid_mask = None
        if depth_array is not None:
            self.set_depth(depth_array)
        elif depth_path is not None:
            depth = cv2.imread(depth_path, cv2.IMREAD_UNCHANGED)
            if depth is None:
                raise FileNotFoundError(f"无法加载深度图：{depth_path}")
            self.set_depth(depth)

        # 初始化各模块处理器
        self.pc_processor = PointCloudProcessor(self.fx, self.fy, self.cx, self.cy)
        self.path_generator = PathGenerator(scan_mode=default_scan, spacing=default_spacing)
        self.path_optimizer = PathOptimizer()
        self.coord_calculator = LocalCoordinateCalculator(method='jiaquan')
        self.visualizer = PathVisualizer()
        self.attention_optimizer = None
    
    def set_depth(self, depth_array):
        """Store raw depth in millimeters before filling invalid pixels for planning."""
        depth = np.asarray(depth_array, dtype=np.float32)
        if depth.ndim == 3:
            depth = depth[:, :, 0]
        if depth.ndim != 2:
            raise ValueError('深度图必须是二维数组')
        self.depth_valid_mask = np.isfinite(depth) & (depth > 0)
        self.raw_depth_mm = np.where(self.depth_valid_mask, depth, 0)
        self.depth_map = None

    def perform_segmentation(self, points, labels=None, bbox=None):
        """Use the current RGB-D snapshot and clear the previous result first."""
        self.current_mask = None
        self.mask_quality_report = None
        self.click_point = None
        if self.raw_depth_mm is None or self.raw_depth_mm.shape != self.original_image.shape[:2]:
            raise ValueError('彩色图和已配准的深度图必须具有相同尺寸')
        if not self.depth_valid_mask.any():
            raise ValueError('深度图中没有有效深度')
        margin = self.safety_margin_mm if self.shrink_factor < 0 else 0.0
        mask, report = self.segmenter.segment(
            self.original_image, points, labels, bbox,
            shrink_px=max(0, self.shrink_factor), safety_margin_mm=margin,
            depth_map=self.raw_depth_mm, fx=self.fx, fy=self.fy,
            depth_valid_mask=self.depth_valid_mask,
            min_area_ratio=self.min_mask_area_ratio, max_area_ratio=self.max_mask_area_ratio,
            min_depth_valid_ratio=self.min_depth_valid_ratio,
        )
        self.current_mask = mask
        self.mask_quality_report = report
        if points is not None:
            positive = next((p for i, p in enumerate(points)
                             if labels is None or int(labels[i]) == 1), None)
            if positive is not None:
                self.click_point = [int(v) for v in positive]
        print(f"分割通过质检: {report['area']} px，有效深度 {report['depth_valid_ratio']:.1%}")
        return mask

    def process_pipeline(self, color_image=None, color_path=None, click_point=None,
                         auto_center=False, enable_visualization=True, *,
                         points=None, labels=None, bbox=None, interactive=False,
                         keep_running=lambda: True, latest_frame=None):
        """Plan from one RGB-D snapshot, with explicit prompts or an interactive preview."""
        self.current_mask = None
        self.mask_quality_report = None
        self.click_point = None
        self.interactive_cancelled = False
        self.scan_points = self.scan_points_3d = self.local_frames = None

        if color_image is not None:
            self.original_image = color_image
        elif color_path is not None:
            self.original_image = cv2.imread(color_path)
            if self.original_image is None:
                raise FileNotFoundError(f"无法加载彩色图：{color_path}")
        else:
            raise ValueError("必须提供 color_image 或 color_path 之一")

        height, width = self.original_image.shape[:2]

        if click_point is not None:
            points = [click_point]
        elif auto_center and points is None and bbox is None:
            points = [(width // 2, height // 2)]

        if points is not None or labels is not None or bbox is not None:
            self.perform_segmentation(points, labels, bbox)
        elif interactive or enable_visualization:
            initial_frame = (self.original_image, self.raw_depth_mm)
            prepared_frame = initial_frame

            def segment(frame, points, labels, bbox):
                nonlocal prepared_frame
                if frame is not prepared_frame:
                    self.set_depth(frame[1])
                    self.original_image = frame[0]
                    prepared_frame = frame
                return self.perform_segmentation(points, labels, bbox)

            mask = select_interactive_mask(
                initial_frame, segment, keep_running, latest_frame=latest_frame
            )
            if mask is None:
                self.interactive_cancelled = True
                self.current_mask = self.mask_quality_report = None
                return None, None, None
        else:
            raise ValueError('未提供分割提示')

        if not keep_running():
            return None, None, None
        return self.plan_selected_mask(self.current_mask, enable_visualization)

    def plan_selected_mask(self, mask, enable_visualization=False, *, save_artifacts=True):
        """Plan one accepted mask, reusing the prepared depth for the current frame."""
        self.scan_points = self.scan_points_3d = self.local_frames = None
        self.current_mask = mask
        if self.depth_map is None:
            self.depth_map = preprocess_depth(self.raw_depth_mm)
        if save_artifacts:
            self.visualize_result(mask, enable_visualization)
            roi_img = extract_masked_roi(self.original_image, mask)
            if enable_visualization:
                cv2.imshow("roi", roi_img)
                cv2.waitKey(500 if threading.current_thread() is threading.main_thread() else 1)
                cv2.destroyWindow("roi")
                cv2.imwrite("roi.png", roi_img)
            result_dir = os.path.expanduser("~/pathplanner_result")
            os.makedirs(result_dir, exist_ok=True)
            cv2.imwrite(os.path.join(result_dir, "roi.png"), roi_img)
        
        # 2.生成彩色点云
        print(f"---3正在生成点云---")
        
        print(f"   original_image shape: {self.original_image.shape}")
        print(f"   depth_map shape: {self.depth_map.shape}")
        print(f"   current_mask shape: {self.current_mask.shape}")
        mask_resized = self.current_mask
        self.pointcloud, self.pointcloud_colors = self.pc_processor.mask_depth_to_color_pointcloud(
            mask_resized, self.depth_map, self.original_image,
            image_horizontally_flipped=self.image_horizontally_flipped
        )
        
        # 检查点云是否成功生成
        if self.pointcloud is None or len(self.pointcloud) == 0:
            print("❌ 点云生成失败，无法继续")
            return None, None, None
        
        # 3.计算点云法向量
        self.calculate_normals()
        
        # 4.生成rgb路径
        print(f"---5正在生成路径点---")
        print(f"   路径生成模式：{self.path_generator.scan_mode}, 步进间隔：{self.path_generator.spacing} 像素")
        contour, self.scan_points = self.path_generator.generate_from_mask(mask_resized)
        print(f"---✅ rgb路径点完成。初始路径点数: {len(self.scan_points)}---")
        
        # 检查路径点是否生成
        if not self.scan_points or len(self.scan_points) == 0:
            print("❌ 路径点生成失败，无法继续")
            return None, None, None
        
        if save_artifacts:
            self.visualizer.visualize_contour_path(
                self.original_image, contour, self.scan_points,
                save=True, show=enable_visualization
            )

        # 6.插值
        print(f"---6正在插值路径点：{self.interpolation_points}/{self.alternate_interpolation_points} 点---")
        self.scan_points, segment_info = self.path_optimizer.interpolate_scan_points(
            self.scan_points, points_per_segment=self.interpolation_points,
            alternate_points=self.alternate_interpolation_points,
        )
        print(f"---✅插值完成，插值后路径点数: {len(self.scan_points)}---")

        # 7.将路径点映射回3D空间
        print(f"---7正在将路径点映射回3D空间---")
        self.scan_points_3d, self.scan_normals, self.scan_Points, \
            self.scan_orig_indices, self.pixel_to_index = self.path_optimizer.map_2d_to_3d(
                self.scan_points, mask_resized, self.pc_processor.get_point_and_normal, 
                segment_info=segment_info
            )
        print(f"---✅映射完成，映射后路径点数: {len(self.scan_points_3d)}---")
        
        # 8. 计算局部坐标系
        print(f"---8正在计算局部坐标系---")
        self.compute_local_frames()
        if not self.local_frames:
            return None, None, None
        print(f"---✅ 局部坐标系计算完成，局部坐标系数量: {len(self.local_frames)}---")

        if enable_visualization:
            self.visualizer.visualize_color_pointcloud(
                self.pointcloud, colors=self.pointcloud_colors, normals=self.normals,
                scan_points_3d=self.scan_points_3d, scan_normals=self.scan_normals,
                local_frames=self.local_frames,
            )

        # 保存点云（无论是否可视化）
        if save_artifacts:
            self.save_pointcloud()

        # # 计算注意力热力图
        # attention_switch = "EGA"  # Geometric, Anisotropic, Advanced, EGA
        # if attention_switch == "Advanced":
        #     researcher2 = AdvancedGeometricAttention(k_neighbors=45)
        #     self.attention_map, att_vals = researcher2.compute_attention(
        #         self.pointcloud, self.normals, self.pixel_to_index, (480, 640)
        #     )
        # elif attention_switch == "Geometric":
        #     researcher = GeometricPhysicalAttention(k_neighbors=45)
        #     self.attention_map, att_vals = researcher.compute_attention(
        #         self.pointcloud, self.normals, self.pixel_to_index, (480, 640)
        #     )
        # elif attention_switch == "Anisotropic":
        #     researcher3 = AnisotropicAttentionSystem(k_neighbors=45)
        #     self.attention_map = researcher3.compute_aat_attention(
        #         self.pointcloud, self.pixel_to_index, (480, 640)
        #     )
        # elif attention_switch == "EGA":
        #     researcher3 = attention_computation.EntropyGuidedAttentionSystem(200)
        #     self.attention_map = researcher3.compute_aat_attention(
        #         self.pointcloud, self.pixel_to_index, (480, 640)
        #     )
        # else:
        #     researcher4 = PhysicsAttentionV3(45)
        #     self.attention_map, att_vals = researcher4.compute_attention(
        #         self.pointcloud, self.normals, self.pixel_to_index, (480, 640)
        #     )
        
        # # Attention 优化
        # self.attention_optimizer = AttentionPathOptimizer.AttentionPathOptimizer(
        #     drift_radius=2, densify_threshold=0.6, extra_points=4
        # )
        # self.scan_points, segment_info = self.attention_optimizer.optimize(
        #     self.scan_points, segment_info, self.attention_map
        # )
        # print(f"---✅ Attention 优化完成，最终自适应路径点数: {len(self.scan_points)}---")

        # # 重新映射到3D空间
        # print(f"---7正在将优化后的路径点映射回3D空间---")
        # self.scan_points_3d, self.scan_normals, self.scan_Points, \
        #     self.scan_orig_indices, self.pixel_to_index = self.path_optimizer.map_2d_to_3d(
        #         self.scan_points, mask_resized, self.pc_processor.get_point_and_normal, 
        #         segment_info=segment_info, attention_ture=True
        #     )
        # print(f"---✅映射完成，映射后路径点数: {len(self.scan_points_3d)}---")
        
        # # 重新计算局部坐标系
        # print(f"---8正在计算局部坐标系---")
        # self.compute_local_frames()
        # print(f"---✅ 局部坐标系计算完成，局部坐标系数量: {len(self.local_frames)}---")

        # if self.use_attention_density:
        #     # 可视化注意力
        #     mask_binary = (mask_resized > 0.5).astype(np.uint8)
        #     masked_image = self.original_image.copy()
        #     masked_image[mask_binary == 0] = [0, 0, 0]
        #     self.maskroi = masked_image
            
        #     if enable_visualization:
        #         vis_img = visualize_internal_attention(
        #             masked_image=masked_image,
        #             attention_map=self.attention_map,
        #             alpha=0.5,
        #             highlight_percentile=95,
        #             draw_contours=True,
        #             mask_binary=mask_binary
        #         )
        # else:
        #     # 即使不计算注意力，也生成 maskroi 用于后续显示
        #     mask_binary = (mask_resized > 0.5).astype(np.uint8)
        #     self.maskroi = self.original_image.copy()
        #     self.maskroi[mask_binary == 0] = [0, 0, 0]
        
        # # 显示点云
        # if enable_visualization:
        #     print(f"---9正在可视化点云---")
        #     self.visualizer.visualize_color_pointcloud(
        #         self.pointcloud, 
        #         colors=self.pointcloud_colors,
        #         normals=self.normals,
        #         scan_points_3d=self.scan_points_3d,
        #         scan_normals=self.scan_normals,
        #         local_frames=self.local_frames
        #     )
        #     print(f"---✅ 点云可视化完成---")
        
        return self.scan_points, self.local_frames, self.scan_points_3d
    
    def calculate_normals(self):
        """计算法向量（委托给 PointCloudProcessor）"""
        self.normals = self.pc_processor.calculate_normals(
            self.pointcloud, 
            self.pointcloud_colors
        )
    
    def compute_local_frames(self):
        """计算局部坐标系（委托给 LocalCoordinateCalculator）"""
        if self.scan_points_3d is None or len(self.scan_points_3d) == 0:
            print("❌ 没有3D路径点，无法计算局部坐标系")
            return
        
        # 调用 LocalCoordinateCalculator 的 compute 方法
        # 返回的是字典列表格式，与 visualization.py 兼容
        self.local_frames = self.coord_calculator.compute(
            self.scan_points_3d,
            self.scan_normals,
            self.scan_orig_indices,
            alpha=1.0
        )
    def local_frames_to_scan_points(self):
        """将局部坐标系转换为输出格式"""
        return self.coord_calculator.frames_to_scan_points(self.local_frames)
    
    def save_pointcloud(self):
        """保存点云到文件"""
        try:
            import open3d as o3d
            import os
            
            if self.pointcloud is None or len(self.pointcloud) == 0:
                print("⚠️ 点云为空，无法保存")
                return
            
            # 创建点云对象
            pcd = o3d.geometry.PointCloud()
            pcd.points = o3d.utility.Vector3dVector(self.pointcloud)
            
            if self.pointcloud_colors is not None:
                pcd.colors = o3d.utility.Vector3dVector(self.pointcloud_colors)
            
            if self.normals is not None:
                pcd.normals = o3d.utility.Vector3dVector(self.normals)
            
            # 保存路径：使用绝对路径 /home/zyj/Code/pathplannernode/result/output.ply

            result_dir = os.path.expanduser("~/pathplanner_result")
            os.makedirs(result_dir, exist_ok=True)
           
            
            save_path = os.path.join(result_dir, "output.ply")
            o3d.io.write_point_cloud(save_path, pcd)
            print(f"💾 点云已保存: {save_path} ({len(self.pointcloud)} 个点)")
            
        except Exception as e:
            print(f"❌ 保存点云失败: {e}")
    
    def visualize_result(self, mask, enable_visualization=True):
        """可视化分割结果（委托给 PathVisualizer）"""
        self.visualizer.visualize_segmentation_result(
            self.original_image,
            self.current_mask,
            self.click_point,
            save=True,
            show=enable_visualization
        )


def main(input_path, output_path):
    """
    主函数
    
    Args:
        input_path: 输入路径（包含 depth.png 和 color.png）
        output_path: 输出路径
    """
    input_path_str = str(input_path)
    depth_path = os.path.join(input_path_str, "depth.png")
    color_path = os.path.join(input_path_str, "color.png")
    
    # 创建交互式分割实例
    interactive_seg = InteractiveSegmentationROS2(depth_path=depth_path)
    
    # 运行完整流程
    interactive_seg.process_pipeline(color_path=color_path)
    
    return interactive_seg.scan_points_3d


if __name__ == "__main__":
    # 示例用法
    if len(sys.argv) < 2:
        print("用法：python attention_path_ros2.py <input_folder>")
        print("输入文件夹应包含 depth.png 和 color.png")
        sys.exit(1)
    
    input_folder = sys.argv[1]
    output_folder = "./result"
    os.makedirs(output_folder, exist_ok=True)

    print(f"可选参数配置：掩码沿边界收缩 10 mm,路径点数{default_InterPoins}，扫描方式{default_scan}，步进间隔{default_spacing}")
    
    result = main(input_folder, output_folder)
    if result is None or len(result) == 0:
        sys.exit("未生成有效路径")
    print(f"✅ 处理完成，生成 {len(result)} 个路径点")
