#include <SDL2/SDL.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>

// 窗口尺寸
#define WINDOW_WIDTH 1200
#define WINDOW_HEIGHT 800

// 模拟常量（对应原JS）
#define U_FIELD 0
#define V_FIELD 1
#define FLUID_CELL 0
#define AIR_CELL 1
#define SOLID_CELL 2

// 鼠标状态
typedef struct {
    int is_pressed;  // 左键是否按下
    float x;         // 鼠标X（模拟坐标）
    float y;         // 鼠标Y（模拟坐标）
} MouseState;

// 浮点值钳位
static float clamp(float x, float min, float max) {
    if (x < min) return min;
    if (x > max) return max;
    return x;
}

// FLIP流体模拟器结构体（对应原JS的FlipFluid类）
typedef struct {
    // 流体网格参数
    float density;
    int fNumX, fNumY;
    float h;
    float fInvSpacing;
    int fNumCells;

    // 速度场、压力场等数组
    float *u, *v, *du, *dv;
    float *prevU, *prevV;
    float *p, *s;
    int *cellType;
    float *cellColor;

    // 粒子参数
    int maxParticles;
    float *particlePos;    // [x0,y0,x1,y1,...]
    float *particleColor;  // [r0,g0,b0,r1,g1,b1,...]
    float *particleVel;    // [vx0,vy0,vx1,vy1,...]
    float *particleDensity;
    float particleRestDensity;
    float particleRadius;
    float pInvSpacing;
    int pNumX, pNumY, pNumCells;
    int *numCellParticles;
    int *firstCellParticle;
    int *cellParticleIds;
    int numParticles;

    // 模拟缩放（像素→模拟坐标）
    float simHeight;
    float cScale;
    float simWidth;
} FlipFluid;

// 创建FLIP流体模拟器
FlipFluid* flip_fluid_create(float density, float width, float height, float spacing, 
                            float particleRadius, int maxParticles, float simHeight) {
    FlipFluid *fluid = (FlipFluid*)malloc(sizeof(FlipFluid));
    if (!fluid) return NULL;

    // 初始化流体网格
    fluid->density = density;
    fluid->fNumX = (int)floor(width / spacing) + 1;
    fluid->fNumY = (int)floor(height / spacing) + 1;
    fluid->h = fmax(width / fluid->fNumX, height / fluid->fNumY);
    fluid->fInvSpacing = 1.0f / fluid->h;
    fluid->fNumCells = fluid->fNumX * fluid->fNumY;

    // 分配网格数组内存
    fluid->u = (float*)calloc(fluid->fNumCells, sizeof(float));
    fluid->v = (float*)calloc(fluid->fNumCells, sizeof(float));
    fluid->du = (float*)calloc(fluid->fNumCells, sizeof(float));
    fluid->dv = (float*)calloc(fluid->fNumCells, sizeof(float));
    fluid->prevU = (float*)calloc(fluid->fNumCells, sizeof(float));
    fluid->prevV = (float*)calloc(fluid->fNumCells, sizeof(float));
    fluid->p = (float*)calloc(fluid->fNumCells, sizeof(float));
    fluid->s = (float*)calloc(fluid->fNumCells, sizeof(float));
    fluid->cellType = (int*)calloc(fluid->fNumCells, sizeof(int));
    fluid->cellColor = (float*)calloc(3 * fluid->fNumCells, sizeof(float));

    // 初始化粒子参数
    fluid->maxParticles = maxParticles;
    fluid->particlePos = (float*)calloc(2 * maxParticles, sizeof(float));
    fluid->particleColor = (float*)calloc(3 * maxParticles, sizeof(float));
    fluid->particleVel = (float*)calloc(2 * maxParticles, sizeof(float));
    fluid->particleDensity = (float*)calloc(fluid->fNumCells, sizeof(float));
    fluid->particleRestDensity = 0.0f;
    fluid->particleRadius = particleRadius;
    fluid->pInvSpacing = 1.0f / (2.2f * particleRadius);
    fluid->pNumX = (int)floor(width * fluid->pInvSpacing) + 1;
    fluid->pNumY = (int)floor(height * fluid->pInvSpacing) + 1;
    fluid->pNumCells = fluid->pNumX * fluid->pNumY;
    fluid->numCellParticles = (int*)calloc(fluid->pNumCells, sizeof(int));
    fluid->firstCellParticle = (int*)calloc(fluid->pNumCells + 1, sizeof(int));
    fluid->cellParticleIds = (int*)calloc(maxParticles, sizeof(int));
    fluid->numParticles = 0;

    // 初始化粒子颜色（默认蓝色系）
    for (int i = 0; i < maxParticles; i++) {
        fluid->particleColor[3 * i + 2] = 1.0f; // B通道初始为1
    }

    // 模拟坐标缩放
    fluid->simHeight = simHeight;
    fluid->cScale = WINDOW_HEIGHT / simHeight;
    fluid->simWidth = WINDOW_WIDTH / fluid->cScale;

    // 初始化固体边界（网格边缘设为固体）
    for (int i = 0; i < fluid->fNumX; i++) {
        for (int j = 0; j < fluid->fNumY; j++) {
            int cellNr = i * fluid->fNumY + j;
            if (i == 0 || i == fluid->fNumX - 1 || j == 0 || j == fluid->fNumY - 1) {
                fluid->cellType[cellNr] = SOLID_CELL;
                fluid->s[cellNr] = 0.0f;
            } else {
                fluid->cellType[cellNr] = AIR_CELL;
                fluid->s[cellNr] = 1.0f;
            }
        }
    }

    // 生成初始流体粒子（中心矩形区域）
    float startX = fluid->simWidth * 0.3f;
    float startY = fluid->simHeight * 0.5f;
    float endX = fluid->simWidth * 0.7f;
    float endY = fluid->simHeight * 0.8f;
    float step = particleRadius * 1.2f;
    int cnt = 0;
    for (float y = startY; y < endY && cnt < maxParticles; y += step) {
        for (float x = startX; x < endX && cnt < maxParticles; x += step) {
            fluid->particlePos[2 * cnt] = x;
            fluid->particlePos[2 * cnt + 1] = y;
            fluid->particleVel[2 * cnt] = 0.0f;
            fluid->particleVel[2 * cnt + 1] = 0.0f;
            cnt++;
        }
    }
    fluid->numParticles = cnt;

    return fluid;
}

// 释放FLIP流体模拟器内存
void flip_fluid_destroy(FlipFluid *fluid) {
    if (!fluid) return;
    free(fluid->u);
    free(fluid->v);
    free(fluid->du);
    free(fluid->dv);
    free(fluid->prevU);
    free(fluid->prevV);
    free(fluid->p);
    free(fluid->s);
    free(fluid->cellType);
    free(fluid->cellColor);
    free(fluid->particlePos);
    free(fluid->particleColor);
    free(fluid->particleVel);
    free(fluid->particleDensity);
    free(fluid->numCellParticles);
    free(fluid->firstCellParticle);
    free(fluid->cellParticleIds);
    free(fluid);
}

// 积分粒子位置/速度（对应原JS的integrateParticles）
void flip_fluid_integrate_particles(FlipFluid *fluid, float dt, float gravity) {
    for (int i = 0; i < fluid->numParticles; i++) {
        fluid->particleVel[2 * i + 1] += dt * gravity;
        fluid->particlePos[2 * i] += fluid->particleVel[2 * i] * dt;
        fluid->particlePos[2 * i + 1] += fluid->particleVel[2 * i + 1] * dt;
    }
}

// 粒子分离（避免重叠，对应原JS的pushParticlesApart）
void flip_fluid_push_particles_apart(FlipFluid *fluid, int numIters) {
    float colorDiffusionCoeff = 0.001f;

    // 统计每个网格的粒子数
    memset(fluid->numCellParticles, 0, fluid->pNumCells * sizeof(int));
    for (int i = 0; i < fluid->numParticles; i++) {
        float x = fluid->particlePos[2 * i];
        float y = fluid->particlePos[2 * i + 1];
        int xi = (int)clamp(floor(x * fluid->pInvSpacing), 0, fluid->pNumX - 1);
        int yi = (int)clamp(floor(y * fluid->pInvSpacing), 0, fluid->pNumY - 1);
        int cellNr = xi * fluid->pNumY + yi;
        fluid->numCellParticles[cellNr]++;
    }

    // 计算前缀和
    int first = 0;
    for (int i = 0; i < fluid->pNumCells; i++) {
        first += fluid->numCellParticles[i];
        fluid->firstCellParticle[i] = first;
    }
    fluid->firstCellParticle[fluid->pNumCells] = first;

    // 填充粒子到网格
    for (int i = 0; i < fluid->numParticles; i++) {
        float x = fluid->particlePos[2 * i];
        float y = fluid->particlePos[2 * i + 1];
        int xi = (int)clamp(floor(x * fluid->pInvSpacing), 0, fluid->pNumX - 1);
        int yi = (int)clamp(floor(y * fluid->pInvSpacing), 0, fluid->pNumY - 1);
        int cellNr = xi * fluid->pNumY + yi;
        fluid->firstCellParticle[cellNr]--;
        fluid->cellParticleIds[fluid->firstCellParticle[cellNr]] = i;
    }

    // 推开重叠粒子
    float minDist = 2.0f * fluid->particleRadius;
    float minDist2 = minDist * minDist;
    for (int iter = 0; iter < numIters; iter++) {
        for (int i = 0; i < fluid->numParticles; i++) {
            float px = fluid->particlePos[2 * i];
            float py = fluid->particlePos[2 * i + 1];
            int pxi = (int)floor(px * fluid->pInvSpacing);
            int pyi = (int)floor(py * fluid->pInvSpacing);
            int x0 = (int)fmax(pxi - 1, 0);
            int y0 = (int)fmax(pyi - 1, 0);
            int x1 = (int)fmin(pxi + 1, fluid->pNumX - 1);
            int y1 = (int)fmin(pyi + 1, fluid->pNumY - 1);

            for (int xi = x0; xi <= x1; xi++) {
                for (int yi = y0; yi <= y1; yi++) {
                    int cellNr = xi * fluid->pNumY + yi;
                    int first = fluid->firstCellParticle[cellNr];
                    int last = fluid->firstCellParticle[cellNr + 1];
                    for (int j = first; j < last; j++) {
                        int id = fluid->cellParticleIds[j];
                        if (id == i) continue;
                        float qx = fluid->particlePos[2 * id];
                        float qy = fluid->particlePos[2 * id + 1];
                        float dx = qx - px;
                        float dy = qy - py;
                        float d2 = dx * dx + dy * dy;
                        if (d2 > minDist2 || d2 == 0.0f) continue;
                        float d = sqrtf(d2);
                        float s = 0.5f * (minDist - d) / d;
                        dx *= s;
                        dy *= s;
                        fluid->particlePos[2 * i] -= dx;
                        fluid->particlePos[2 * i + 1] -= dy;
                        fluid->particlePos[2 * id] += dx;
                        fluid->particlePos[2 * id + 1] += dy;

                        // 颜色扩散
                        for (int k = 0; k < 3; k++) {
                            float color0 = fluid->particleColor[3 * i + k];
                            float color1 = fluid->particleColor[3 * id + k];
                            float color = (color0 + color1) * 0.5f;
                            fluid->particleColor[3 * i + k] = color0 + (color - color0) * colorDiffusionCoeff;
                            fluid->particleColor[3 * id + k] = color1 + (color - color1) * colorDiffusionCoeff;
                        }
                    }
                }
            }
        }
    }
}

// 粒子碰撞检测（边界+障碍物，对应原JS的handleParticleCollisions）
void flip_fluid_handle_particle_collisions(FlipFluid *fluid, float obstacleX, float obstacleY, float obstacleRadius) {
    float h = 1.0f / fluid->fInvSpacing;
    float r = fluid->particleRadius;
    float or = obstacleRadius;
    float minDist = or + r;
    float minDist2 = minDist * minDist;
    float minX = h + r;
    float maxX = (fluid->fNumX - 1) * h - r;
    float minY = h + r;
    float maxY = (fluid->fNumY - 1) * h - r;

    for (int i = 0; i < fluid->numParticles; i++) {
        float x = fluid->particlePos[2 * i];
        float y = fluid->particlePos[2 * i + 1];

        // 障碍物碰撞
        float dx = x - obstacleX;
        float dy = y - obstacleY;
        float d2 = dx * dx + dy * dy;
        if (d2 < minDist2) {
            // 粒子跟随障碍物移动（简化版，原JS逻辑）
            fluid->particleVel[2 * i] = 0.0f;
            fluid->particleVel[2 * i + 1] = 0.0f;
            // 推开粒子避免穿透
            float d = sqrtf(d2);
            float s = (minDist - d) / d;
            x += dx * s;
            y += dy * s;
        }

        // 边界碰撞
        if (x < minX) { x = minX; fluid->particleVel[2 * i] = 0.0f; }
        if (x > maxX) { x = maxX; fluid->particleVel[2 * i] = 0.0f; }
        if (y < minY) { y = minY; fluid->particleVel[2 * i + 1] = 0.0f; }
        if (y > maxY) { y = maxY; fluid->particleVel[2 * i + 1] = 0.0f; }

        fluid->particlePos[2 * i] = x;
        fluid->particlePos[2 * i + 1] = y;
    }
}

// 更新粒子密度（对应原JS的updateParticleDensity）
void flip_fluid_update_particle_density(FlipFluid *fluid) {
    int n = fluid->fNumY;
    float h = fluid->h;
    float h1 = fluid->fInvSpacing;
    float h2 = 0.5f * h;
    memset(fluid->particleDensity, 0, fluid->fNumCells * sizeof(float));

    for (int i = 0; i < fluid->numParticles; i++) {
        float x = fluid->particlePos[2 * i];
        float y = fluid->particlePos[2 * i + 1];
        x = clamp(x, h, (fluid->fNumX - 1) * h);
        y = clamp(y, h, (fluid->fNumY - 1) * h);

        int x0 = (int)floor((x - h2) * h1);
        float tx = ((x - h2) - x0 * h) * h1;
        int x1 = (int)fmin(x0 + 1, fluid->fNumX - 2);
        int y0 = (int)floor((y - h2) * h1);
        float ty = ((y - h2) - y0 * h) * h1;
        int y1 = (int)fmin(y0 + 1, fluid->fNumY - 2);

        float sx = 1.0f - tx;
        float sy = 1.0f - ty;

        if (x0 < fluid->fNumX && y0 < fluid->fNumY) fluid->particleDensity[x0 * n + y0] += sx * sy;
        if (x1 < fluid->fNumX && y0 < fluid->fNumY) fluid->particleDensity[x1 * n + y0] += tx * sy;
        if (x1 < fluid->fNumX && y1 < fluid->fNumY) fluid->particleDensity[x1 * n + y1] += tx * ty;
        if (x0 < fluid->fNumX && y1 < fluid->fNumY) fluid->particleDensity[x0 * n + y1] += sx * ty;
    }

    // 初始化静止密度
    if (fluid->particleRestDensity == 0.0f) {
        float sum = 0.0f;
        int numFluidCells = 0;
        for (int i = 0; i < fluid->fNumCells; i++) {
            if (fluid->cellType[i] == FLUID_CELL) {
                sum += fluid->particleDensity[i];
                numFluidCells++;
            }
        }
        if (numFluidCells > 0) {
            fluid->particleRestDensity = sum / numFluidCells;
        }
    }
}

// 速度场/粒子速度传递（对应原JS的transferVelocities）
void flip_fluid_transfer_velocities(FlipFluid *fluid, int toGrid, float flipRatio) {
    int n = fluid->fNumY;
    float h = fluid->h;
    float h1 = fluid->fInvSpacing;
    float h2 = 0.5f * h;

    if (toGrid) {
        memcpy(fluid->prevU, fluid->u, fluid->fNumCells * sizeof(float));
        memcpy(fluid->prevV, fluid->v, fluid->fNumCells * sizeof(float));
        memset(fluid->du, 0, fluid->fNumCells * sizeof(float));
        memset(fluid->dv, 0, fluid->fNumCells * sizeof(float));
        memset(fluid->u, 0, fluid->fNumCells * sizeof(float));
        memset(fluid->v, 0, fluid->fNumCells * sizeof(float));

        // 更新单元格类型
        for (int i = 0; i < fluid->fNumCells; i++) {
            fluid->cellType[i] = (fluid->s[i] == 0.0f) ? SOLID_CELL : AIR_CELL;
        }
        for (int i = 0; i < fluid->numParticles; i++) {
            float x = fluid->particlePos[2 * i];
            float y = fluid->particlePos[2 * i + 1];
            int xi = (int)clamp(floor(x * h1), 0, fluid->fNumX - 1);
            int yi = (int)clamp(floor(y * h1), 0, fluid->fNumY - 1);
            int cellNr = xi * n + yi;
            if (fluid->cellType[cellNr] == AIR_CELL) {
                fluid->cellType[cellNr] = FLUID_CELL;
            }
        }
    }

    // 处理U/V分量
    for (int component = 0; component < 2; component++) {
        float dx = (component == 0) ? 0.0f : h2;
        float dy = (component == 0) ? h2 : 0.0f;
        float *f = (component == 0) ? fluid->u : fluid->v;
        float *prevF = (component == 0) ? fluid->prevU : fluid->prevV;
        float *d = (component == 0) ? fluid->du : fluid->dv;

        for (int i = 0; i < fluid->numParticles; i++) {
            float x = fluid->particlePos[2 * i];
            float y = fluid->particlePos[2 * i + 1];
            x = clamp(x, h, (fluid->fNumX - 1) * h);
            y = clamp(y, h, (fluid->fNumY - 1) * h);

            int x0 = (int)fmin(floor((x - dx) * h1), fluid->fNumX - 2);
            float tx = ((x - dx) - x0 * h) * h1;
            int x1 = (int)fmin(x0 + 1, fluid->fNumX - 2);
            int y0 = (int)fmin(floor((y - dy) * h1), fluid->fNumY - 2);
            float ty = ((y - dy) - y0 * h) * h1;
            int y1 = (int)fmin(y0 + 1, fluid->fNumY - 2);

            float sx = 1.0f - tx;
            float sy = 1.0f - ty;
            float d0 = sx * sy;
            float d1 = tx * sy;
            float d2 = tx * ty;
            float d3 = sx * ty;

            int nr0 = x0 * n + y0;
            int nr1 = x1 * n + y0;
            int nr2 = x1 * n + y1;
            int nr3 = x0 * n + y1;

            if (toGrid) {
                float pv = fluid->particleVel[2 * i + component];
                f[nr0] += pv * d0; d[nr0] += d0;
                f[nr1] += pv * d1; d[nr1] += d1;
                f[nr2] += pv * d2; d[nr2] += d2;
                f[nr3] += pv * d3; d[nr3] += d3;
            } else {
                int offset = (component == 0) ? n : 1;
                float valid0 = (fluid->cellType[nr0] != AIR_CELL || fluid->cellType[nr0 - offset] != AIR_CELL) ? 1.0f : 0.0f;
                float valid1 = (fluid->cellType[nr1] != AIR_CELL || fluid->cellType[nr1 - offset] != AIR_CELL) ? 1.0f : 0.0f;
                float valid2 = (fluid->cellType[nr2] != AIR_CELL || fluid->cellType[nr2 - offset] != AIR_CELL) ? 1.0f : 0.0f;
                float valid3 = (fluid->cellType[nr3] != AIR_CELL || fluid->cellType[nr3 - offset] != AIR_CELL) ? 1.0f : 0.0f;

                float v = fluid->particleVel[2 * i + component];
                float den = valid0 * d0 + valid1 * d1 + valid2 * d2 + valid3 * d3;
                if (den > 0.0f) {
                    float picV = (valid0 * d0 * f[nr0] + valid1 * d1 * f[nr1] + valid2 * d2 * f[nr2] + valid3 * d3 * f[nr3]) / den;
                    float corr = (valid0 * d0 * (f[nr0] - prevF[nr0]) + valid1 * d1 * (f[nr1] - prevF[nr1]) +
                                 valid2 * d2 * (f[nr2] - prevF[nr2]) + valid3 * d3 * (f[nr3] - prevF[nr3])) / den;
                    float flipV = v + corr;
                    fluid->particleVel[2 * i + component] = (1.0f - flipRatio) * picV + flipRatio * flipV;
                }
            }
        }

        if (toGrid) {
            // 归一化速度场
            for (int i = 0; i < fluid->fNumCells; i++) {
                if (d[i] > 0.0f) {
                    f[i] /= d[i];
                }
            }
            // 恢复固体单元格速度
            for (int i = 0; i < fluid->fNumX; i++) {
                for (int j = 0; j < fluid->fNumY; j++) {
                    int cellNr = i * n + j;
                    int solid = (fluid->cellType[cellNr] == SOLID_CELL);
                    if (solid || (i > 0 && fluid->cellType[(i - 1) * n + j] == SOLID_CELL)) {
                        fluid->u[cellNr] = fluid->prevU[cellNr];
                    }
                    if (solid || (j > 0 && fluid->cellType[i * n + j - 1] == SOLID_CELL)) {
                        fluid->v[cellNr] = fluid->prevV[cellNr];
                    }
                }
            }
        }
    }
}

// 不可压缩性求解（压力求解，对应原JS的solveIncompressibility）
void flip_fluid_solve_incompressibility(FlipFluid *fluid, int numIters, float dt, float overRelaxation, int compensateDrift) {
    memset(fluid->p, 0, fluid->fNumCells * sizeof(float));
    memcpy(fluid->prevU, fluid->u, fluid->fNumCells * sizeof(float));
    memcpy(fluid->prevV, fluid->v, fluid->fNumCells * sizeof(float));

    int n = fluid->fNumY;
    float cp = fluid->density * fluid->h / dt;

    for (int iter = 0; iter < numIters; iter++) {
        for (int i = 1; i < fluid->fNumX - 1; i++) {
            for (int j = 1; j < fluid->fNumY - 1; j++) {
                int cellNr = i * n + j;
                if (fluid->cellType[cellNr] != FLUID_CELL) continue;

                int left = (i - 1) * n + j;
                int right = (i + 1) * n + j;
                int bottom = i * n + j - 1;
                int top = i * n + j + 1;

                float sx0 = fluid->s[left];
                float sx1 = fluid->s[right];
                float sy0 = fluid->s[bottom];
                float sy1 = fluid->s[top];
                float s = sx0 + sx1 + sy0 + sy1;
                if (s == 0.0f) continue;

                float div = fluid->u[right] - fluid->u[cellNr] + fluid->v[top] - fluid->v[cellNr];
                // 漂移补偿
                if (fluid->particleRestDensity > 0.0f && compensateDrift) {
                    float k = 1.0f;
                    float compression = fluid->particleDensity[cellNr] - fluid->particleRestDensity;
                    if (compression > 0.0f) {
                        div -= k * compression;
                    }
                }

                float p = -div / s;
                p *= overRelaxation;
                fluid->p[cellNr] += cp * p;

                fluid->u[cellNr] -= sx0 * p;
                fluid->u[right] += sx1 * p;
                fluid->v[cellNr] -= sy0 * p;
                fluid->v[top] += sy1 * p;
            }
        }
    }
}

// 更新粒子颜色（对应原JS的updateParticleColors）
void flip_fluid_update_particle_colors(FlipFluid *fluid) {
    float h1 = fluid->fInvSpacing;
    for (int i = 0; i < fluid->numParticles; i++) {
        float s = 0.01f;
        fluid->particleColor[3 * i] = clamp(fluid->particleColor[3 * i] - s, 0.0f, 1.0f);
        fluid->particleColor[3 * i + 1] = clamp(fluid->particleColor[3 * i + 1] - s, 0.0f, 1.0f);
        fluid->particleColor[3 * i + 2] = clamp(fluid->particleColor[3 * i + 2] + s, 0.0f, 1.0f);

        float x = fluid->particlePos[2 * i];
        float y = fluid->particlePos[2 * i + 1];
        int xi = (int)clamp(floor(x * h1), 1, fluid->fNumX - 1);
        int yi = (int)clamp(floor(y * h1), 1, fluid->fNumY - 1);
        int cellNr = xi * fluid->fNumY + yi;

        float d0 = fluid->particleRestDensity;
        if (d0 > 0.0f) {
            float relDensity = fluid->particleDensity[cellNr] / d0;
            if (relDensity < 0.7f) {
                fluid->particleColor[3 * i] = 0.8f;
                fluid->particleColor[3 * i + 1] = 0.8f;
                fluid->particleColor[3 * i + 2] = 1.0f;
            }
        }
    }
}

// 设置科学配色（对应原JS的setSciColor）
void flip_fluid_set_sci_color(FlipFluid *fluid, int cellNr, float val, float minVal, float maxVal) {
    val = fminf(fmaxf(val, minVal), maxVal - 0.0001f);
    float d = maxVal - minVal;
    val = (d == 0.0f) ? 0.5f : (val - minVal) / d;
    float m = 0.25f;
    int num = (int)floor(val / m);
    float s = (val - num * m) / m;
    float r, g, b;

    switch (num) {
        case 0: r = 0.0f; g = s; b = 1.0f; break;
        case 1: r = 0.0f; g = 1.0f; b = 1.0f - s; break;
        case 2: r = s; g = 1.0f; b = 0.0f; break;
        case 3: r = 1.0f; g = 1.0f - s; b = 0.0f; break;
        default: r = 1.0f; g = 0.0f; b = 0.0f; break;
    }

    fluid->cellColor[3 * cellNr] = r;
    fluid->cellColor[3 * cellNr + 1] = g;
    fluid->cellColor[3 * cellNr + 2] = b;
}

// 更新单元格颜色（对应原JS的updateCellColors）
void flip_fluid_update_cell_colors(FlipFluid *fluid) {
    memset(fluid->cellColor, 0, 3 * fluid->fNumCells * sizeof(float));
    for (int i = 0; i < fluid->fNumCells; i++) {
        if (fluid->cellType[i] == SOLID_CELL) {
            fluid->cellColor[3 * i] = 0.5f;
            fluid->cellColor[3 * i + 1] = 0.5f;
            fluid->cellColor[3 * i + 2] = 0.5f;
        } else if (fluid->cellType[i] == FLUID_CELL) {
            float d = fluid->particleDensity[i];
            if (fluid->particleRestDensity > 0.0f) {
                d /= fluid->particleRestDensity;
            }
            flip_fluid_set_sci_color(fluid, i, d, 0.0f, 2.0f);
        }
    }
}

// 单步模拟（对应原JS的simulate）
void flip_fluid_simulate(FlipFluid *fluid, float dt, float gravity, float flipRatio,
                         int numPressureIters, int numParticleIters, float overRelaxation,
                         int compensateDrift, int separateParticles,
                         float obstacleX, float obstacleY, float obstacleRadius) {
    int numSubSteps = 1;
    float sdt = dt / numSubSteps;

    for (int step = 0; step < numSubSteps; step++) {
        flip_fluid_integrate_particles(fluid, sdt, gravity);
        if (separateParticles) {
            flip_fluid_push_particles_apart(fluid, numParticleIters);
        }
        flip_fluid_handle_particle_collisions(fluid, obstacleX, obstacleY, obstacleRadius);
        flip_fluid_transfer_velocities(fluid, 1, flipRatio);
        flip_fluid_update_particle_density(fluid);
        flip_fluid_solve_incompressibility(fluid, numPressureIters, sdt, overRelaxation, compensateDrift);
        flip_fluid_transfer_velocities(fluid, 0, flipRatio);
    }

    flip_fluid_update_particle_colors(fluid);
    flip_fluid_update_cell_colors(fluid);
}

// SDL画圆辅助函数
void SDL_RenderDrawCircle(SDL_Renderer *renderer, int x, int y, int radius) {
    int offsetx = 0, offsety = radius;
    int d = radius - 1;
    int dx = 1, dy = 1;
    int err = dx - (radius << 1);

    while (offsetx <= offsety) {
        SDL_RenderDrawPoint(renderer, x + offsetx, y + offsety);
        SDL_RenderDrawPoint(renderer, x + offsety, y + offsetx);
        SDL_RenderDrawPoint(renderer, x - offsetx, y + offsety);
        SDL_RenderDrawPoint(renderer, x - offsety, y + offsetx);
        SDL_RenderDrawPoint(renderer, x + offsetx, y - offsety);
        SDL_RenderDrawPoint(renderer, x + offsety, y - offsetx);
        SDL_RenderDrawPoint(renderer, x - offsetx, y - offsety);
        SDL_RenderDrawPoint(renderer, x - offsety, y - offsetx);

        if (err <= 0) {
            offsetx++;
            err += dx;
            dx += 2;
        }
        if (err > 0) {
            offsety--;
            dy += 2;
            err += dy - (radius << 1);
        }
    }
}

// 渲染流体（粒子+网格+障碍物）
void render_fluid(SDL_Renderer *renderer, FlipFluid *fluid, float obstacleX, float obstacleY, float obstacleRadius, int showGrid) {
    // 清空画布（黑色背景）
    SDL_SetRenderDrawColor(renderer, 0, 0, 0, 255);
    SDL_RenderClear(renderer);

    // 渲染网格（可选）
    if (showGrid) {
        float h = fluid->h;
        for (int i = 0; i < fluid->fNumX; i++) {
            for (int j = 0; j < fluid->fNumY; j++) {
                int cellNr = i * fluid->fNumY + j;
                float x = i * h * fluid->cScale;
                float y = (fluid->simHeight - j * h) * fluid->cScale; // Y轴翻转（SDL原点在左上角）
                float w = h * fluid->cScale;
                float h_px = h * fluid->cScale;

                SDL_Color color = {
                    (Uint8)(fluid->cellColor[3 * cellNr] * 255),
                    (Uint8)(fluid->cellColor[3 * cellNr + 1] * 255),
                    (Uint8)(fluid->cellColor[3 * cellNr + 2] * 255),
                    255
                };
                SDL_SetRenderDrawColor(renderer, color.r, color.g, color.b, color.a);
                SDL_Rect rect = { (int)x, (int)(y - h_px), (int)w, (int)h_px };
                SDL_RenderFillRect(renderer, &rect);
            }
        }
    }

    // 渲染粒子
    for (int i = 0; i < fluid->numParticles; i++) {
        float x = fluid->particlePos[2 * i] * fluid->cScale;
        float y = (fluid->simHeight - fluid->particlePos[2 * i + 1]) * fluid->cScale; // Y轴翻转
        SDL_Color color = {
            (Uint8)(fluid->particleColor[3 * i] * 255),
            (Uint8)(fluid->particleColor[3 * i + 1] * 255),
            (Uint8)(fluid->particleColor[3 * i + 2] * 255),
            255
        };
        SDL_SetRenderDrawColor(renderer, color.r, color.g, color.b, color.a);
        // 绘制粒子（小圆点）
        SDL_RenderDrawPoint(renderer, (int)x, (int)y);
    }

    // 渲染障碍物小球
    int obsX = (int)(obstacleX * fluid->cScale);
    int obsY = (int)((fluid->simHeight - obstacleY) * fluid->cScale); // Y轴翻转
    int obsRadius = (int)(obstacleRadius * fluid->cScale);
    SDL_SetRenderDrawColor(renderer, 255, 0, 0, 255); // 红色障碍物
    SDL_RenderDrawCircle(renderer, obsX, obsY, obsRadius);

    // 刷新渲染
    SDL_RenderPresent(renderer);
}

// 坐标转换：SDL像素坐标 → 模拟坐标
void screen_to_sim(FlipFluid *fluid, int screenX, int screenY, float *simX, float *simY) {
    *simX = (float)screenX / fluid->cScale;
    *simY = fluid->simHeight - (float)screenY / fluid->cScale; // Y轴翻转
}

int main(int argc, char *argv[]) {
    // 初始化SDL
    if (SDL_Init(SDL_INIT_VIDEO) < 0) {
        fprintf(stderr, "SDL初始化失败: %s\n", SDL_GetError());
        return 1;
    }

    // 创建窗口和渲染器
    SDL_Window *window = SDL_CreateWindow(
        "FLIP Fluid (鼠标拖动红色小球)",
        SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
        WINDOW_WIDTH, WINDOW_HEIGHT,
        SDL_WINDOW_SHOWN
    );
    SDL_Renderer *renderer = SDL_CreateRenderer(window, -1, SDL_RENDERER_ACCELERATED | SDL_RENDERER_PRESENTVSYNC);
    if (!window || !renderer) {
        fprintf(stderr, "创建窗口/渲染器失败: %s\n", SDL_GetError());
        SDL_Quit();
        return 1;
    }

    // 初始化FLIP流体模拟器
    float simHeight = 3.0f; // 模拟高度（对应原JS）
    FlipFluid *fluid = flip_fluid_create(
        1000.0f,    // 密度
        WINDOW_WIDTH / (WINDOW_HEIGHT / simHeight), // 模拟宽度
        simHeight,  // 模拟高度
        0.05f,      // 网格间距
        0.015f,     // 粒子半径
        8000,       // 最大粒子数
        simHeight
    );
    if (!fluid) {
        fprintf(stderr, "创建流体模拟器失败\n");
        SDL_DestroyRenderer(renderer);
        SDL_DestroyWindow(window);
        SDL_Quit();
        return 1;
    }

    // 模拟参数（对应原JS的scene）
    float gravity = -9.81f;
    float dt = 1.0f / 60.0f;
    float flipRatio = 0.9f;
    int numPressureIters = 100;
    int numParticleIters = 2;
    float overRelaxation = 1.9f;
    int compensateDrift = 1;
    int separateParticles = 1;
    int showGrid = 0;

    // 障碍物参数（红色小球）
    float obstacleX = fluid->simWidth * 0.5f;
    float obstacleY = fluid->simHeight * 0.3f;
    float obstacleRadius = 0.15f;

    // 鼠标状态
    MouseState mouse = {0, 0.0f, 0.0f};

    // 主循环
    int running = 1;
    SDL_Event event;
    while (running) {
        // 事件处理
        while (SDL_PollEvent(&event)) {
            switch (event.type) {
                case SDL_QUIT:
                    running = 0;
                    break;
                case SDL_MOUSEBUTTONDOWN:
                    if (event.button.button == SDL_BUTTON_LEFT) {
                        // 左键按下：检测是否点击到障碍物
                        int mx = event.button.x;
                        int my = event.button.y;
                        float simX, simY;
                        screen_to_sim(fluid, mx, my, &simX, &simY);
                        float dx = simX - obstacleX;
                        float dy = simY - obstacleY;
                        if (sqrtf(dx*dx + dy*dy) < obstacleRadius) {
                            mouse.is_pressed = 1;
                            mouse.x = simX;
                            mouse.y = simY;
                        }
                    }
                    break;
                case SDL_MOUSEBUTTONUP:
                    if (event.button.button == SDL_BUTTON_LEFT) {
                        mouse.is_pressed = 0;
                    }
                    break;
                case SDL_MOUSEMOTION:
                    if (mouse.is_pressed) {
                        // 鼠标拖动：更新障碍物位置
                        int mx = event.motion.x;
                        int my = event.motion.y;
                        float simX, simY;
                        screen_to_sim(fluid, mx, my, &simX, &simY);
                        obstacleX = simX;
                        obstacleY = simY;
                    }
                    break;
                case SDL_KEYDOWN:
                    // 按G键切换网格显示
                    if (event.key.keysym.sym == SDLK_g) {
                        showGrid = !showGrid;
                    }
                    break;
            }
        }

        // 单步模拟
        flip_fluid_simulate(
            fluid, dt, gravity, flipRatio,
            numPressureIters, numParticleIters, overRelaxation,
            compensateDrift, separateParticles,
            obstacleX, obstacleY, obstacleRadius
        );

        // 渲染
        render_fluid(renderer, fluid, obstacleX, obstacleY, obstacleRadius, showGrid);

        // 控制帧率（60FPS）
        SDL_Delay(16);
    }

    // 清理资源
    flip_fluid_destroy(fluid);
    SDL_DestroyRenderer(renderer);
    SDL_DestroyWindow(window);
    SDL_Quit();

    return 0;
}
