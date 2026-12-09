function F = foldLoops(row, x, nRows)
    % stacks every complete loop of the played file on the loop clock
    %   row     N x 1 qRef row of each sample, counting loops (row 0 = first row of the first loop)
    %   x       N x M values;  nRows  rows in one loop
    %   F       nRows x M x loops
    first = ceil(row(1)/nRows);
    last = floor((row(end) + 1)/nRows) - 1;
    F = zeros(nRows, size(x, 2), max(last - first + 1, 0));
    for k = first:last
        F(:,:,k-first+1) = interp1(row, x, k*nRows + (0:nRows-1)');
    end
end
