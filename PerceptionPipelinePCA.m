function pointCloud2D(DetectColor)
    % --- 1. Setup RealSense Pipeline ---
    pipe = realsense.pipeline();
    profile = pipe.start();
    dev = profile.get_device();
    depth_sensor = dev.first('depth_sensor');
    depth_scaling = depth_sensor.get_depth_scale();
    depth_stream = profile.get_stream(realsense.stream.depth).as('video_stream_profile');
    depth_intrinsics = depth_stream.get_intrinsics();
    
    for i = 1:10, fs = pipe.wait_for_frames(); end
    align_to_depth = realsense.align(realsense.stream.depth);
    fs = align_to_depth.process(fs);
    
    depth = fs.get_depth_frame();
    color = fs.get_color_frame();
    depth_data = double(depth.get_data());
    depth_frame = permute(reshape(depth_data',[depth.get_width(), depth.get_height()]),[2 1]);
    color_data = color.get_data();
    color_frame = permute(reshape(color_data, [3, color.get_width(), color.get_height()]), [3 2 1]);
    
    pipe.stop();

    % --- 2. HSV Segmentation ---
    hsv_img = rgb2hsv(color_frame);
    H = hsv_img(:,:,1); S = hsv_img(:,:,2); V = hsv_img(:,:,3);

    combinedMask = false(size(H)); 
        detectColor = DetectColor;
        switch detectColor
            case 'Green',  hueMask = (H >= 0.22) & (H <= 0.44);
            case 'Blue',   hueMask = (H >= 0.50) & (H <= 0.72);
            case 'Yellow', hueMask = (H >= 0.05) & (H <= 0.19);
            case 'Red',    hueMask = (H >= 0.00 & H <= 0.055) | (H >= 0.945 & H <= 1.00);
        end
    combinedMask = combinedMask | (hueMask & (S >= 0.4) & (V >= 0.2)); 
    combinedMask = bwareaopen(combinedMask, 500); 

    % --- 3. Prepare Visualization Canvas ---
    filtered_depth = depth_frame;
    filtered_depth(~combinedMask) = 0; 
    
    fx = depth_intrinsics.fx; fy = depth_intrinsics.fy;
    ppx = depth_intrinsics.ppx; ppy = depth_intrinsics.ppy;
    intrinsics = cameraIntrinsics([fx, fy], [ppx, ppy], size(depth_frame));
    ptCloud = pcfromdepth(filtered_depth, 1/depth_scaling, intrinsics, 'ColorImage', color_frame);
    
    figure('Name', 'Multi-Frame Visualization', 'Color', 'w');
    pcshow(ptCloud, 'VerticalAxisDir', 'Down', 'MarkerSize', 40);
    hold on;
    
    % --- NEW: Plot the Fixed Camera Frame at (0,0,0) ---
    camScale = 0.1; % 10cm axes for the camera
    % Camera X (Red), Y (Green), Z (Blue)
    quiver3(0, 0, 0, camScale, 0, 0, 'r', 'LineWidth', 3, 'MaxHeadSize', 0.5);
    quiver3(0, 0, 0, 0, camScale, 0, 'g', 'LineWidth', 3, 'MaxHeadSize', 0.5);
    quiver3(0, 0, 0, 0, 0, camScale, 'b', 'LineWidth', 3, 'MaxHeadSize', 0.5);
    text(0, 0, -0.02, 'CAMERA FRAME', 'FontSize', 10, 'FontWeight', 'bold', 'Color', 'k');

    % --- 4. Dynamic Frame Calculation (2D Method) ---
    [labeledImage, numObjects] = bwlabel(combinedMask);
    stats = regionprops(labeledImage, 'Centroid', 'Orientation');
    
    for k = 1:numObjects
        u = round(stats(k).Centroid(1));
        v = round(stats(k).Centroid(2));
        angle2D = stats(k).Orientation 
        
        rowRange = max(1, v-1):min(size(depth_frame, 1), v+1);
        colRange = max(1, u-1):min(size(depth_frame, 2), u+1);
        z_meters = median(reshape(depth_frame(rowRange, colRange), [], 1)) * depth_scaling;
        
        if z_meters <= 0, continue; end
        
        x_meters = (u - ppx) * z_meters / fx;
        y_meters = (v - ppy) * z_meters / fy;
        
        % Convert 2D angle to 3D vectors
        rad = deg2rad(-angle2D); 
        x_dir = [cos(rad); sin(rad); 0]; 
        y_dir = [-sin(rad); cos(rad); 0];
        z_dir = [0; 0; -1]; % Pointing back toward camera
        
        % Transformation Matrix
        T_2D_approx = [x_dir, y_dir, z_dir, [x_meters; y_meters; z_meters]; 
                       0, 0, 0, 1];
                   
        s = 0.05;
        quiver3(x_meters, y_meters, z_meters, x_dir(1)*s, x_dir(2)*s, x_dir(3)*s, 'r', 'LineWidth', 2);
        quiver3(x_meters, y_meters, z_meters, y_dir(1)*s, y_dir(2)*s, y_dir(3)*s, 'g', 'LineWidth', 2);
        quiver3(x_meters, y_meters, z_meters, z_dir(1)*s, z_dir(2)*s, z_dir(3)*s, 'b', 'LineWidth', 2);
        
        fprintf('Block %d Transformation Matrix:\n', k);
        disp(T_2D_approx);
    end
    
    title('Camera Frame (Large) vs Block Frames (Small)');
    xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
    grid on; view(3);
end