function paths = generate_paths()
% Generate 5 fixed paths (square diagonals + edges + parallel line)

    paths = cell(5,1);

    % Rover 4: diagonal (bottom-left -> top-right)
    paths{4} = [...
     2 2;
    10 10;
    14 14;
    17 17];

    % Rover 1: diagonal (top-left -> bottom-right)
    paths{1} = [...
     5 20;
    10 15;
    15 10;
    20  5;];

    % Rover 2: top horizontal line
    paths{2} = [...
     3 10;
    10 10;
    20 10;
    22 10];

    % Rover 5: bottom horizontal line
    paths{5} = [...
    10  2;
    10  5;
    10 15;
    10 23];

    % Rover 3: middle line (parallel to the diagonal)
    paths{3} = [...
     1  6;
     5 10;
    12 17;
    15 20];
end
