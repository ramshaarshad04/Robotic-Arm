function pointCloudHSV()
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
    
    Colors = {'Red', 'Green', 'Blue', 'Yellow'};
    combinedMask = false(size(H)); 
    for i = 1:length(Colors)
        detectColor = Colors{i};
        switch detectColor
            case 'Green',  hueMask = (H >= 0.22) & (H <= 0.44);
            case 'Blue',   hueMask = (H >= 0.50) & (H <= 0.72);
            case 'Yellow', hueMask = (H >= 0.05) & (H <= 0.19);
            case 'Red',    hueMask = (H >= 0.00 & H <= 0.055) | (H >= 0.945 & H <= 1.00);
        end
        combinedMask = combinedMask | (hueMask & (S >= 0.4) & (V >= 0.2)); 
    end
    combinedMask = bwareaopen(combinedMask, 500); 

    % --- 3. Prepare Visualization Canvas ---
    % We create the figure and point cloud FIRST so quiver3 has a place to go
    filtered_depth = depth_frame;
    filtered_depth(~combinedMask) = 0; 
    
    fx = depth_intrinsics.fx; fy = depth_intrinsics.fy;
    ppx = depth_intrinsics.ppx; ppy = depth_intrinsics.ppy;
    intrinsics = cameraIntrinsics([fx, fy], [ppx, ppy], size(depth_frame));
    ptCloud = pcfromdepth(filtered_depth, 1/depth_scaling, intrinsics, 'ColorImage', color_frame);
    
    figure('Name', 'Block Local Frame Assignment', 'Color', 'w');
    pcshow(ptCloud, 'VerticalAxisDir', 'Down', 'MarkerSize', 40);
    hold on;
    
    % Plot Camera Origin
    plot3(0, 0, 0, 'rs', 'MarkerSize', 12, 'LineWidth', 3);
    text(0.02, 0.02, 0, ' CAMERA', 'FontSize', 10, 'FontWeight', 'bold', 'Color', 'r');

    % --- 4. Dynamic Frame Calculation & Mounting ---
    [labeledImage, numObjects] = bwlabel(combinedMask);
    stats = regionprops(labeledImage, 'Centroid');
    
    fprintf('\n--- Transformation Matrices (^C T _B) ---\n');

    for k = 1:numObjects
        % 2D Centroid
        u = round(stats(k).Centroid(1));
        v = round(stats(k).Centroid(2));
        
        % Depth Centroid
        rowRange = max(1, v-1):min(size(depth_frame, 1), v+1);
        colRange = max(1, u-1):min(size(depth_frame, 2), u+1);
        z_meters = median(reshape(depth_frame(rowRange, colRange), [], 1)) * depth_scaling;
        
        if z_meters <= 0, continue; end
        
        x_meters = (u - ppx) * z_meters / fx;
        y_meters = (v - ppy) * z_meters / fy;
        
        % Extract 3D points for PCA
        idx = find(labeledImage == k);
        Z_pts = double(depth_frame(idx)) * depth_scaling;
        [v_pts, u_pts] = ind2sub(size(labeledImage), idx);
        X_pts = (u_pts - ppx) .* Z_pts / fx;
        Y_pts = (v_pts - ppy) .* Z_pts / fy;
        
        blockPoints = [X_pts, Y_pts, Z_pts];
        blockPoints = blockPoints(Z_pts > 0, :); 

        if size(blockPoints, 1) > 20
            [coeff, ~, ~] = pca(blockPoints);
            
            x_axis = coeff(:,1); % Long side
            y_axis = coeff(:,2); % Short side
            z_axis = coeff(:,3); % Normal
            
            % Flip Z to point OUTSIDE (toward camera)
            % Vector from block to camera is -[x,y,z]
            if dot(z_axis, -[x_meters; y_meters; z_meters]) < 0
                z_axis = -z_axis;
            end
            
            % Maintain Right-Hand Rule (z = x cross y)
            if dot(cross(x_axis, y_axis), z_axis) < 0
                y_axis = -y_axis;
            end
            
            % Construct Matrix
            T_cam_block = [x_axis, y_axis, z_axis, [x_meters; y_meters; z_meters]; 
                           0, 0, 0, 1]
            
            fprintf('Block %d:\n', k);
            disp(T_cam_block);

            % --- MOUNTING THE AXES ON THE BLOCKS ---
            s = 0.06; % Scale of the arrows (6cm)
            % Red = X (Long), Green = Y (Short), Blue = Z (Out)
            quiver3(x_meters, y_meters, z_meters, x_axis(1)*s, x_axis(2)*s, x_axis(3)*s, 'r', 'LineWidth', 2.5, 'MaxHeadSize', 2);
            quiver3(x_meters, y_meters, z_meters, y_axis(1)*s, y_axis(2)*s, y_axis(3)*s, 'g', 'LineWidth', 2.5, 'MaxHeadSize', 2);
            quiver3(x_meters, y_meters, z_meters, z_axis(1)*s, z_axis(2)*s, z_axis(3)*s, 'b', 'LineWidth', 2.5, 'MaxHeadSize', 2);
            
            % Label the block
            text(x_meters, y_meters, z_meters - 0.04, sprintf('Block %d', k), ...
                'Color', 'w', 'FontSize', 10, 'FontWeight', 'bold', 'HorizontalAlignment', 'center');
        end
    end
    
    title('Mounted Block Frames: X (Red-Long), Y (Green), Z (Blue-Out)');
    xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
    grid on; view(3);
end