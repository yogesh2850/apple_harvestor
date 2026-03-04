/**
 * A_star_multidim.cpp
 *
 * Implements a Dijkstra/A* pathfinding algorithm on a 2D image.
 * The algorithm finds the shortest path between a green-pixel start point
 * and a blue-pixel end point, while avoiding white obstacles.
 * Obstacles are dilated by a robot footprint (length x breadth) before
 * planning, so the robot body is accounted for as a point mass.
 * The resulting path is animated frame-by-frame using OpenCV.
 */

#include "opencv2/highgui/highgui.hpp"
#include "opencv2/core/core.hpp"
#include "opencv2/imgproc/imgproc.hpp"
#include <bits/stdc++.h>
#include <iostream>

// Image dimensions (pixels) used as array bounds
#define ROWS 400
#define COLS 640
// #define ROWS 600
// #define COLS 1000

// Robot footprint size (pixels) used for obstacle dilation
#define length 10
#define breadth 10

using namespace std;
using namespace cv;

// Load the environment map; white pixels = free space, dark pixels = obstacles.
// Green pixel(s) mark the start; blue pixel(s) mark the goal.
Mat image = imread("Test1.png", 1);

// Binary (grayscale) map: 255 = free, 0 = obstacle
Mat img(image.rows, image.cols, CV_8UC1, Scalar(0));

// Dilated binary map: obstacles expanded by half the robot footprint so the
// robot can be treated as a dimensionless point during planning
Mat imgdil(image.rows, image.cols, CV_8UC1, Scalar(0));

// Node structure: each cell stores its grid position, its parent cell
// (for path reconstruction), and its cumulative cost/heuristic value.
struct Nodes
{
    int row;
    int col;
    int parent_r;  // row index of the parent node
    int parent_c;  // col index of the parent node
    float heu;     // g(n) + h(n): cost-so-far plus heuristic estimate
};
Nodes node[ROWS][COLS], current;

// Min-heap comparator: the node with the lowest heuristic value is
// processed first (standard open-list priority queue for A*).
struct myComparator
{
    bool operator()(Nodes const &n1, Nodes const &n2)
    {
        return n1.heu > n2.heu;
    }
};

/**
 * cost()
 * Returns the Euclidean distance from the global start (s0,s1) to the
 * candidate cell (i1,j1), scaled by 0.001.
 * This acts as g(n) - the actual cost accumulated along the path.
 */
float cost(int s0, int s1, int i0, int j0, int i1, int j1, int pr, int pc)
{
    return (sqrt(pow(s0 - i1, 2) + pow(s1 - j1, 2)) * 0.001);
}

/**
 * heuristic()
 * Combines an octile-distance h(n) with the cost g(n).
 * NOTE: The h(n) term is currently multiplied by 0, reducing the algorithm
 * to Dijkstra's (pure cost, no heuristic). Set the multiplier to 1 to
 * enable true A* behaviour.
 *
 * Parameters:
 *   (s0,s1)  - start cell coordinates
 *   (i0,j0)  - goal cell coordinates
 *   (i1,j1)  - neighbour cell being evaluated
 *   (pr,pc)  - parent cell coordinates (unused here, reserved for extensions)
 */
float heuristic(int s0, int s1, int i0, int j0, int i1, int j1, int pr, int pc)
{
    float heuristic, D = 1, D2 = sqrt(2);
    int dx = abs(i1 - i0);
    int dy = abs(j1 - j0);
    // Octile distance: allows diagonal movement at cost sqrt(2)
    heuristic = D * (dx + dy) + (D2 - 2 * D) * min(dx, dy);
    return (heuristic * 0 + cost(s0, s1, i0, j0, i1, j1, pr, pc)); //Dijkstra
}

int main()
{
    // open   - min-heap of nodes yet to be expanded (A* open list)
    // closed - LIFO stack of expanded nodes (used for path reconstruction)
    // dr     - LIFO stack holding the final path from start to goal
    priority_queue<Nodes, vector<Nodes>, myComparator> open;
    stack<Nodes> closed, dr;
    int end[2] = {0}, start[2] = {0};
    int stsum = 0, endsum = 0, cs = 0, ce = 0;

    // Visited array: prevents re-expanding already settled nodes
    bool isVisited[ROWS][COLS];
    memset(isVisited, false, sizeof(isVisited));

    // --- Pass 1: scan image to locate start/goal and build binary obstacle map ---
    for (int i = 0; i < image.rows; i++)
    {
        for (int j = 0; j < image.cols; j++)
        {
            // Pure green pixel (B=0, G=255, R=0) -> start region
            if (image.at<Vec3b>(i, j)[0] == 0 && image.at<Vec3b>(i, j)[1] == 255 && image.at<Vec3b>(i, j)[2] == 0)
            {
                // Accumulate coordinates to compute centroid later
                start[0] += i;
                start[1] += j;
                cs++;
            }
            // Pure blue pixel (B=255, G=0, R=0) -> goal region
            else if (image.at<Vec3b>(i, j)[0] == 0 && image.at<Vec3b>(i, j)[1] == 0 && image.at<Vec3b>(i, j)[2] == 255)
            {
                // Accumulate coordinates to compute centroid later
                end[0] += i;
                end[1] += j;
                ce++;
            }

            // Initialise every node: infinite cost, no parent
            node[i][j].row = i;
            node[i][j].col = j;
            node[i][j].heu = FLT_MAX;
            node[i][j].parent_r = -1;
            node[i][j].parent_c = -1;

            // Bright pixels (>=127 in all channels) are free space; dark = obstacle
            if (image.at<Vec3b>(i, j)[0] >= 127 && image.at<Vec3b>(i, j)[1] >= 127 && image.at<Vec3b>(i, j)[2] >= 127)
                img.at<uchar>(i, j) = 255; // free
            else
                img.at<uchar>(i, j) = 0;   // obstacle
        }
    }

    // --- Pass 2: manual dilation - expand every obstacle pixel by k = max(length,breadth)/2 ---
    // This inflates obstacles so that the robot (modelled as a point) cannot
    // pass within half its own footprint of any obstacle edge.
    for (int i = 0; i < image.rows; i++)
    {
        for (int j = 0; j < image.cols; j++)
        {
            int c = 0, k = max(length / 2, breadth / 2);
            // Check all pixels in the k-neighbourhood
            for (int x = i - k; x <= i + k && x < img.rows && x >= 0; x++)
            {
                for (int y = j - k; y <= j + k && y < img.cols && y >= 0; y++)
                {
                    if (img.at<uchar>(x, y) == 255)
                    {
                        c++;
                    }
                }
            }
            // If any neighbour is free-space, mark as free; otherwise copy original
            if (c > 0)
            {
                imgdil.at<uchar>(i, j) = 255;
            }
            else
            {
                imgdil.at<uchar>(i, j) = img.at<uchar>(i, j);
            }
        }
    }

    // Compute centroid of the start region and initialise its node
    start[0] /= cs;
    start[1] /= cs;
    printf("Start node initialized at (%d, %d)\n", start[0], start[1]);
    node[start[0]][start[1]].row = start[0];
    node[start[0]][start[1]].col = start[1];
    node[start[0]][start[1]].parent_r = start[2]; // intentional self-reference (sentinel)
    node[start[0]][start[1]].parent_c = start[1];
    node[start[0]][start[1]].heu = 0;
    open.push(node[start[0]][start[1]]); // seed the open list

    // Compute centroid of the goal region
    end[0] /= ce;
    end[1] /= ce;
    printf("Destination node initialized at (%d, %d)\n", end[0], end[1]);
    node[end[0]][end[1]].row = end[0];
    node[end[0]][end[1]].col = end[1];
    node[end[0]][end[1]].parent_r = -1; // to be filled when reached
    node[end[0]][end[1]].parent_c = -1;
    node[end[0]][end[1]].heu = 0;

    /*-----------------------------------------------------------A-star Algorithm----------------------------------------------------------------*/
    // Standard A* loop: expand the lowest-cost node until the goal is reached
    // or the open list is exhausted (no path exists).
    bool foundDest = false;
    while (!open.empty() && !foundDest)
    {
        // Pop the best node and mark it as settled
        current = open.top();
        closed.push(current);
        open.pop();
        isVisited[current.row][current.col] = true;

        // Examine all 8-connected neighbours
        for (int x = current.row - 1; x <= current.row + 1 && x < image.rows && x >= 0; x++)
        {
            for (int y = current.col - 1; y <= current.col + 1 && y < image.cols && y >= 0; y++)
            {
                // Skip the current cell itself and already-visited cells
                if (x != current.row || y != current.col && isVisited[x][y] == false)
                {
                    // Goal-test: record parent and stop search
                    if (x == end[0] && y == end[1])
                    {
                        foundDest = true;
                        node[x][y].parent_r = current.row;
                        node[x][y].parent_c = current.col;
                        closed.push(node[x][y]);
                        isVisited[x][y] = true;
                        cout << "Destination reached" << endl;
                        break;
                    }
                    // Skip cells that fall inside a dilated obstacle (255 = obstacle in imgdil)
                    if (imgdil.at<uchar>(x, y) == 255)
                    {
                        continue;
                    }
                    // Relaxation step: update node if a better path is found
                    if (heuristic(start[0], start[1], end[0], end[1], x, y, current.row, current.col) < node[x][y].heu)
                    {
                        node[x][y].row = x;
                        node[x][y].col = y;
                        node[x][y].heu = heuristic(start[0], start[1], end[0], end[1], x, y, current.row, current.col);
                        node[x][y].parent_r = current.row;
                        node[x][y].parent_c = current.col;
                        open.push(node[x][y]); // re-insert with updated cost
                    }
                }
            }
            if (foundDest)
                break;
        }
        if (!foundDest && open.empty() && closed.top().row != end[0] && closed.top().col != end[1])
            cout << "Failed!"
                 << "\n";
    }
    cout << closed.top().row << "|" << closed.top().col << "\n";
    /*--------------------------------------------------------------------------------------------------------------------------------------------*/

    // --- Path reconstruction: walk parent pointers from goal back to start ---
    // 'dr' will hold the path in start->goal order (LIFO gives correct order
    // when we push from goal to start and then pop start to goal).
    dr.push(closed.top());
    while (1)
    {
        int temp_r = dr.top().parent_r;
        int temp_c = dr.top().parent_c;
        dr.push(node[temp_r][temp_c]);
        if (temp_r == start[0] && temp_c == start[1])
        {
            cout << "Over\n";
            break;
        }
    }

    // --- Visualisation: animate the path one step at a time ---
    // At each step, draw the robot bounding box (length x breadth) in yellow
    // and mark the exact path pixel in yellow on the master image.
    namedWindow("Win", WINDOW_NORMAL);
    while (!dr.empty())
    {
        Mat image1 = image.clone(); // fresh copy of the map for each frame

        // Draw left and right vertical edges of the bounding box
        for (int i = dr.top().row - breadth / 2; i <= dr.top().row + breadth / 2; i++)
        {
            image1.at<Vec3b>(i, dr.top().col - length / 2)[0] = 255;
            image1.at<Vec3b>(i, dr.top().col - length / 2)[1] = 255;
            image1.at<Vec3b>(i, dr.top().col - length / 2)[2] = 0;
            image1.at<Vec3b>(i, dr.top().col + length / 2)[0] = 255;
            image1.at<Vec3b>(i, dr.top().col + length / 2)[1] = 255;
            image1.at<Vec3b>(i, dr.top().col + length / 2)[2] = 0;
        }
        // Draw top and bottom horizontal edges of the bounding box
        for (int j = dr.top().col - length / 2; j <= dr.top().col + length / 2; j++)
        {
            image1.at<Vec3b>(dr.top().row - breadth / 2, j)[0] = 255;
            image1.at<Vec3b>(dr.top().row - breadth / 2, j)[1] = 255;
            image1.at<Vec3b>(dr.top().row - breadth / 2, j)[2] = 0;
            image1.at<Vec3b>(dr.top().row + breadth / 2, j)[0] = 255;
            image1.at<Vec3b>(dr.top().row + breadth / 2, j)[1] = 255;
            image1.at<Vec3b>(dr.top().row + breadth / 2, j)[2] = 0;
        }
        // Permanently mark the path pixel on the master image (yellow trail)
        image.at<Vec3b>(dr.top().row, dr.top().col)[0] = 255;
        image.at<Vec3b>(dr.top().row, dr.top().col)[1] = 255;
        image.at<Vec3b>(dr.top().row, dr.top().col)[2] = 0;
        imshow("Win", image1);

        waitKey(5); // 5 ms between frames (~200 fps animation)
        dr.pop();
    }
    waitKey(0); // hold final frame until user closes the window
}
