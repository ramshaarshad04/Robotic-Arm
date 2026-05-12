function  [pos, angles] = pointCloudHSV_depth(input_color)
    pos = [];
    angles = [];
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
    detectColor = input_color;
    switch detectColor
        case 'Green',  hueMask = (H >= 0.20) & (H <= 0.50);
        case 'Blue',   hueMask = (H >= 0.56) & (H <= 0.72);
        case 'Yellow', hueMask = (H >= 0.05) & (H <= 0.20);
        case 'Red',    hueMask = (H >= 0.00 & H <= 0.06) | (H >= 0.945 & H <= 1.00);
    end
    combinedMask = hueMask & (S >= 0.35) & (V >= 0.30);
    combinedMask = bwareaopen(combinedMask, 100); 

    % --- 3. Depth-Based Top Face Extraction ---
    depth_mm = depth_frame * (depth_scaling * 1000);

    [labeledImage_pre, numObjects_pre] = bwlabel(combinedMask);
    cleanedMask = false(size(combinedMask));

    for k = 1:numObjects_pre
        idx = find(labeledImage_pre == k);
        z_vals = depth_mm(idx);
        z_vals_valid = z_vals(z_vals > 0);

        if numel(z_vals_valid) < 20
            continue;
        end

        % Use the CLOSEST depth cluster = top face of cube
        % (top face is closest to camera, side face is further away)
        z_min_cluster = min(z_vals_valid);
        depth_tolerance_mm = 15; % ±15mm around the closest face

        blobMask = (labeledImage_pre == k);
        depthValidMask = (depth_mm >= z_min_cluster) & ...
                         (depth_mm <= (z_min_cluster + depth_tolerance_mm));

        filteredBlobMask = blobMask & depthValidMask;
        filteredBlobMask = bwareaopen(filteredBlobMask, 100);

        cleanedMask = cleanedMask | filteredBlobMask;
    end

    combinedMask = cleanedMask;

    % --- 4. Perception Overlay ---
    figure('Name', 'Perception Overlay');
    imshow(color_frame); hold on;
    visboundaries(combinedMask, 'Color', 'r');
    
    % --- 5. Prepare Point Cloud ---
    filtered_depth = depth_frame;
    filtered_depth(~combinedMask) = 0; 
    
    fx = depth_intrinsics.fx;
    fy = depth_intrinsics.fy;
    ppx = depth_intrinsics.ppx; 
    ppy = depth_intrinsics.ppy;
    intrinsics = cameraIntrinsics([fx, fy], [ppx, ppy], size(depth_frame));
    
    ptCloud = pcfromdepth(filtered_depth, 1/(depth_scaling * 1000), intrinsics, 'ColorImage', color_frame);
    
    figure('Name', 'Block Local Frame Assignment', 'Color', 'w');
    pcshow(ptCloud, 'VerticalAxisDir', 'Down', 'MarkerSize', 40);
    hold on;
    plot3(0, 0, 0, 'rs', 'MarkerSize', 12, 'LineWidth', 3);
    text(20, 20, 0, ' CAMERA', 'FontSize', 10, 'FontWeight', 'bold', 'Color', 'r');
    
    % --- 6. Dynamic Frame Calculation ---
    [labeledImage, numObjects] = bwlabel(combinedMask);
    
    figure('Name', '2D Perception Overlay');
    imshow(color_frame); hold on;
    visboundaries(combinedMask, 'Color', 'r', 'LineWidth', 1);


    for k = 1:numObjects
        % 1. Get 3D Points for this block
        idx = find(labeledImage == k);
        if isempty(idx), continue; end
        
        Z_pts = double(depth_frame(idx)) * (depth_scaling * 1000);
        [v_pts, u_pts] = ind2sub(size(labeledImage), idx);
        X_pts = (u_pts - ppx) .* Z_pts / fx;
        Y_pts = (v_pts - ppy) .* Z_pts / fy;
        
        % 2. Calculate 3D Centroid (camera frame)
        x_mm = mean(X_pts);
        y_mm = mean(Y_pts);
        z_mm = mean(Z_pts);
        
        % 3. Plot 2D Centroid on Image
        plot(mean(u_pts), mean(v_pts), 'g+', 'MarkerSize', 15, 'LineWidth', 2);
        text(mean(u_pts), mean(v_pts)-20, sprintf('B%d', k), 'Color', 'g', 'FontWeight', 'bold');

        if z_mm <= 0 || abs(x_mm) > 300, continue; end
        
        % 4. PCA for Orientation
        blockPoints = [X_pts, Y_pts, Z_pts];
        [coeff, ~, ~] = pca(blockPoints);


        x_axis = coeff(:,1); y_axis = coeff(:,2); z_axis = coeff(:,3);
        proj1 = blockPoints * x_axis;
        proj2 = blockPoints * y_axis;
        length_block = max(proj1) - min(proj1)
        width_block  = max(proj2) - min(proj2)
        max_gripper  = 40;
        SQUARE_TOL   = 12; % mm — if sides differ by less than this, treat as square top

        side_diff = abs(length_block - width_block);
        isSquareTop = side_diff < SQUARE_TOL;

        fprintf('Block %d: length=%.1fmm, width=%.1fmm, diff=%.1fmm -> %s\n', ...
            k, length_block, width_block, side_diff, ...
            conditional(isSquareTop, 'SQUARE TOP', 'RECTANGULAR'));

        if width_block > max_gripper
            fprintf('Block %d: width %.1fmm exceeds gripper limit. Skipping.\n', k, width_block);
            continue;
        end

        % Ensure Z-axis points toward camera, right-handed system
        if dot(z_axis, -[x_mm; y_mm; z_mm]) < 0, z_axis = -z_axis; end
        if dot(cross(x_axis, y_axis), z_axis) < 0, y_axis = -y_axis; end

        % 5. Transform to Fixed Frame
        cam_height = 660;
        Transform = [-1, 0, 0, 0; 0, 1, 0, 0; 0, 0, -1, cam_height; 0, 0, 0, 1];

        pos_fixed = Transform * [x_mm; y_mm; z_mm; 1];
        pos = [pos; pos_fixed(1), pos_fixed(2), pos_fixed(3)];
        fprintf('Block %d Centroid (Fixed Frame): [%.1f, %.1f, %.1f] mm\n', k, pos_fixed(1), pos_fixed(2), pos_fixed(3));

        % 6. Plot 3D Centroid in Point Cloud Window
        set(0, 'CurrentFigure', findobj('Name', 'Block Local Frame Assignment'));
        plot3(x_mm, y_mm, z_mm, 'yo', 'MarkerSize', 10, 'MarkerFaceColor', 'y');

        s = 60;
        quiver3(x_mm, y_mm, z_mm, x_axis(1)*s, x_axis(2)*s, x_axis(3)*s, 'r', 'LineWidth', 2);
        quiver3(x_mm, y_mm, z_mm, y_axis(1)*s, y_axis(2)*s, y_axis(3)*s, 'g', 'LineWidth', 2);
        quiver3(x_mm, y_mm, z_mm, z_axis(1)*s, z_axis(2)*s, z_axis(3)*s, 'b', 'LineWidth', 2);

        % 7. Angle Calculation — behaviour depends on top face shape
        if isSquareTop
            % Square top: PCA axes are ambiguous, any orientation is grippable
            % Report angle = 0 so the picker never rejects it as diagonal
            angle_diff = 0;
            fprintf('Block %d: Square top\n', k);
        else
            % Rectangular top: long axis is well-defined, check alignment properly
            radial_angle = atan2(y_mm, x_mm);
            block_angle  = atan2(x_axis(2), x_axis(1));
            angle_diff   = abs(radial_angle - block_angle);
            angle_diff   = mod(angle_diff, pi/2);
            if angle_diff > pi/4, angle_diff = pi/2 - angle_diff; end
            fprintf('Block %d: Rectangular top — angle_diff = %.1f deg.\n', k, rad2deg(angle_diff));
        end

        angles = [angles; angle_diff];
    end
    
    title('Mounted Block Frames: X (Red-Long), Y (Green), Z (Blue-Out)');
    xlabel('X (mm)'); ylabel('Y (mm)'); zlabel('Z (mm)');
    grid on; view(3);
end

function out = conditional(cond, a, b)
    if cond, out = a; else, out = b; end
end