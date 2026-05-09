#include <GL/glew.h>
#include <GLFW/glfw3.h>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <igl/readOBJ.h>
#include <igl/project.h>
#include <igl/unproject.h>
#include "MeshDeformation2D.h"
#include <iostream>
#include <vector>
#include <string>
#include <map>
#include <set>

// --- Types ---
struct Handle {
    int v_idx;
    Point target_pos;
};

// --- Global State (Rendering) ---
GLFWwindow* window;
Eigen::Matrix4f mat_model, mat_view, mat_proj;
GLuint shaderProgram, vboV, vboF, vao;
GLint uniModel, uniProj, uniColor, posAttrib;

// --- Global State (App logic) ---
Mesh mesh_orig, mesh_curr;
MeshDeformation2D* deformation = nullptr;
bool run_solver = false;
float camera_zoom = -5.0f;
Eigen::Vector2f camera_pan = {0.0f, 0.0f};
double last_mouse_x, last_mouse_y;
bool is_panning = false;
std::vector<Handle> handles;
std::set<int> fixed_vertices;
int active_handle = -1;
int selected_handle = -1;
bool fix_boundary = true;
bool show_wireframe = false;
bool show_labels = false;
int current_energy = 3; // ARAP default
std::string input_filename;

// --- Function Prototypes ---
void reset_lim();
void update_matrices();
void render_point(const Eigen::Vector3f& p, float size, const float* color);
void render_mesh(const Mesh& mesh, bool wireframe);
void render_handles(const Mesh& mesh, const std::vector<Handle>& handles, const std::set<int>& fixed, int selected, bool fix_b, MeshDeformation2D* def);
void render_labels(const Mesh& mesh, const Eigen::Matrix4f& model, const Eigen::Matrix4f& proj, const Eigen::Vector4f& viewport, int w_win, int h_win);

// --- Implementation ---

void reset_lim() {
    handles.clear();
    fixed_vertices.clear();
    selected_handle = -1;
    mesh_curr = mesh_orig;
    if (deformation) delete deformation;
    deformation = new MeshDeformation2D(mesh_orig, static_cast<MeshDeformation2D::EnergyType>(current_energy));
}

void render_point(const Eigen::Vector3f& p, float size, const float* color) {
    GLuint pbo; glGenBuffers(1, &pbo); glBindBuffer(GL_ARRAY_BUFFER, pbo);
    glBufferData(GL_ARRAY_BUFFER, sizeof(float) * 3, p.data(), GL_STREAM_DRAW);
    glEnableVertexAttribArray(posAttrib); glVertexAttribPointer(posAttrib, 3, GL_FLOAT, GL_FALSE, 0, 0);
    glPointSize(size); glUniform3f(uniColor, color[0], color[1], color[2]);
    glDrawArrays(GL_POINTS, 0, 1);
    glDeleteBuffers(1, &pbo);
}

void render_mesh(const Mesh& mesh, bool wireframe) {
    std::vector<float> V_flat; V_flat.reserve(mesh.vertices.size() * 3);
    for(auto& v : mesh.vertices) { 
        V_flat.push_back((float)v.x); V_flat.push_back((float)v.y); V_flat.push_back((float)v.z); 
    }
    glBindBuffer(GL_ARRAY_BUFFER, vboV); glBufferData(GL_ARRAY_BUFFER, V_flat.size() * sizeof(float), V_flat.data(), GL_DYNAMIC_DRAW);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, vboF); glBufferData(GL_ELEMENT_ARRAY_BUFFER, mesh.elements.size() * sizeof(int), mesh.elements.data(), GL_DYNAMIC_DRAW);

    if (wireframe) {
        glUniform3f(uniColor, 1.0f, 1.0f, 1.0f);
        glPolygonMode(GL_FRONT_AND_BACK, GL_LINE);
    } else {
        glUniform3f(uniColor, 0.7f, 0.8f, 1.0f); // Light blue-gray
        glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
    }
    glDrawElements(GL_TRIANGLES, (GLsizei)mesh.elements.size(), GL_UNSIGNED_INT, 0);
    
    glUniform3f(uniColor, 1.0f, 1.0f, 1.0f);
    glPolygonMode(GL_FRONT_AND_BACK, GL_LINE); 
    glDrawElements(GL_TRIANGLES, (GLsizei)mesh.elements.size(), GL_UNSIGNED_INT, 0);
}

void render_handles(const Mesh& mesh, const std::vector<Handle>& handles, const std::set<int>& fixed, int selected, bool fix_b, MeshDeformation2D* def) {
    float blue[3] = {0.0f, 0.5f, 1.0f}, red[3] = {1.0f, 0.0f, 0.0f}, yellow[3] = {1.0f, 1.0f, 0.0f};
    glDisable(GL_DEPTH_TEST);
    
    if (!handles.empty()) {
        std::vector<float> l_pos;
        for(auto& h : handles) {
            Point p = mesh.vertices[h.v_idx];
            l_pos.push_back((float)p.x); l_pos.push_back((float)p.y); l_pos.push_back((float)p.z);
            l_pos.push_back((float)h.target_pos.x); l_pos.push_back((float)h.target_pos.y); l_pos.push_back((float)h.target_pos.z);
        }
        GLuint lvbo; glGenBuffers(1, &lvbo); glBindBuffer(GL_ARRAY_BUFFER, lvbo);
        glBufferData(GL_ARRAY_BUFFER, l_pos.size()*sizeof(float), l_pos.data(), GL_STREAM_DRAW);
        glEnableVertexAttribArray(posAttrib); glVertexAttribPointer(posAttrib, 3, GL_FLOAT, GL_FALSE, 0, 0);
        glUniform3f(uniColor, 1.0f, 1.0f, 0.0f);
        glDrawArrays(GL_LINES, 0, (GLsizei)handles.size() * 2);
        glDeleteBuffers(1, &lvbo);
    }

    if (fix_b && def) {
        for (int b_idx : def->getBoundaryIndices()) {
            bool is_h = false;
            for(auto& h : handles) if(h.v_idx == b_idx) { is_h = true; break; }
            if (!is_h) render_point({(float)mesh.vertices[b_idx].x, (float)mesh.vertices[b_idx].y, (float)mesh.vertices[b_idx].z}, 5.0f, red);
        }
    }

    for (int i = 0; i < (int)handles.size(); ++i) {
        Eigen::Vector3f tp((float)handles[i].target_pos.x, (float)handles[i].target_pos.y, (float)handles[i].target_pos.z);
        if (fixed.count(handles[i].v_idx)) render_point(tp, 5.0f, red);
        else if (i == selected) render_point(tp, 8.0f, blue);
        else render_point(tp, 5.0f, yellow);
    }
    glEnable(GL_DEPTH_TEST);
}

void render_labels(const Mesh& mesh, const Eigen::Matrix4f& model, const Eigen::Matrix4f& proj, const Eigen::Vector4f& viewport, int w_win, int h_win) {
    std::vector<float> lines;
    auto add_seg = [&](float x1, float y1, float x2, float y2) {
        lines.push_back(x1); lines.push_back(y1); lines.push_back(0);
        lines.push_back(x2); lines.push_back(y2); lines.push_back(0);
    };

    for (int i = 0; i < (int)mesh.vertices.size(); ++i) {
        Eigen::Vector3f s = igl::project({(float)mesh.vertices[i].x, (float)mesh.vertices[i].y, (float)mesh.vertices[i].z}, model, proj, viewport);
        float x = (s.x() / w_win) * 2.0f - 1.0f, y = (s.y() / h_win) * 2.0f - 1.0f;
        std::string str = std::to_string(i);
        float sz = 0.015f, cw = sz * 0.8f;

        for (int c_idx = 0; c_idx < (int)str.size(); ++c_idx) {
            int d = str[c_idx] - '0';
            float x0 = x + c_idx * cw * 1.2f, y0 = y + 0.01f, x1 = x0 + cw, y2 = y0 + sz, ym = y0 + sz * 0.5f;
            static const bool segs[10][7] = {{1,1,1,0,1,1,1}, {0,0,1,0,0,1,0}, {1,0,1,1,1,0,1}, {1,0,1,1,0,1,1}, {0,1,1,1,0,1,0}, {1,1,0,1,0,1,1}, {1,1,0,1,1,1,1}, {1,0,1,0,0,1,0}, {1,1,1,1,1,1,1}, {1,1,1,1,0,1,1}};
            if(segs[d][0]) add_seg(x0, y2, x1, y2); if(segs[d][1]) add_seg(x0, ym, x0, y2); if(segs[d][2]) add_seg(x1, ym, x1, y2); if(segs[d][3]) add_seg(x0, ym, x1, ym); if(segs[d][4]) add_seg(x0, y0, x0, ym); if(segs[d][5]) add_seg(x1, y0, x1, ym); if(segs[d][6]) add_seg(x0, y0, x1, y0);
        }
    }
    
    if (!lines.empty()) {
        glDisable(GL_DEPTH_TEST);
        Eigen::Matrix4f ident = Eigen::Matrix4f::Identity();
        glUniformMatrix4fv(uniModel, 1, GL_FALSE, ident.data());
        glUniformMatrix4fv(uniProj, 1, GL_FALSE, ident.data());
        GLuint lvbo; glGenBuffers(1, &lvbo); glBindBuffer(GL_ARRAY_BUFFER, lvbo);
        glBufferData(GL_ARRAY_BUFFER, lines.size()*sizeof(float), lines.data(), GL_STREAM_DRAW);
        glEnableVertexAttribArray(posAttrib); glVertexAttribPointer(posAttrib, 3, GL_FLOAT, GL_FALSE, 0, 0);
        glUniform3f(uniColor, 0.0f, 1.0f, 0.0f);
        glDrawArrays(GL_LINES, 0, (GLsizei)lines.size()/3);
        glDeleteBuffers(1, &lvbo);
        glEnable(GL_DEPTH_TEST);
        glUniformMatrix4fv(uniModel, 1, GL_FALSE, model.data());
        glUniformMatrix4fv(uniProj, 1, GL_FALSE, proj.data());
    }
}

void checkShader(GLuint shader, std::string type) {
    GLint success; GLchar infoLog[1024];
    if (type != "PROGRAM") {
        glGetShaderiv(shader, GL_COMPILE_STATUS, &success);
        if (!success) { glGetShaderInfoLog(shader, 1024, NULL, infoLog); std::cerr << "SHADER ERROR: " << type << "\n" << infoLog << std::endl; }
    } else {
        glGetProgramiv(shader, GL_LINK_STATUS, &success);
        if (!success) { glGetProgramInfoLog(shader, 1024, NULL, infoLog); std::cerr << "LINK ERROR: " << infoLog << std::endl; }
    }
}

void init_rendering() {
    const char* vs_src = "#version 150\nin vec3 position;\nuniform mat4 modelview, proj;\nvoid main() { gl_Position = proj * modelview * vec4(position, 1.0); }";
    const char* fs_src = "#version 150\nout vec4 outColor;\nuniform vec3 color;\nvoid main() { outColor = vec4(color, 1.0); }";
    GLuint vs = glCreateShader(GL_VERTEX_SHADER); glShaderSource(vs, 1, &vs_src, NULL); glCompileShader(vs); checkShader(vs, "VERTEX");
    GLuint fs = glCreateShader(GL_FRAGMENT_SHADER); glShaderSource(fs, 1, &fs_src, NULL); glCompileShader(fs); checkShader(fs, "FRAGMENT");
    shaderProgram = glCreateProgram(); glAttachShader(shaderProgram, vs); glAttachShader(shaderProgram, fs); glLinkProgram(shaderProgram); checkShader(shaderProgram, "PROGRAM");
    uniModel = glGetUniformLocation(shaderProgram, "modelview"); uniProj = glGetUniformLocation(shaderProgram, "proj"); uniColor = glGetUniformLocation(shaderProgram, "color"); posAttrib = glGetAttribLocation(shaderProgram, "position");
    glGenVertexArrays(1, &vao); glGenBuffers(1, &vboV); glGenBuffers(1, &vboF);
    glBindVertexArray(vao); glBindBuffer(GL_ARRAY_BUFFER, vboV); glEnableVertexAttribArray(posAttrib); glVertexAttribPointer(posAttrib, 3, GL_FLOAT, GL_FALSE, 0, 0); glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, vboF); glBindVertexArray(0);
    glEnable(GL_DEPTH_TEST);
}

void update_matrices() {
    int w, h; glfwGetFramebufferSize(window, &w, &h); if (h == 0) h = 1;
    mat_model = Eigen::Matrix4f::Identity(); mat_view = Eigen::Affine3f(Eigen::Translation3f(camera_pan.x(), camera_pan.y(), -10.0f)).matrix();
    float aspect = (float)w / (float)h, zs = std::max(0.1f, -camera_zoom), l = -aspect*zs, r = aspect*zs, b = -zs, t = zs, n = 0.01f, f = 1000.0f;
    mat_proj = Eigen::Matrix4f::Zero(); mat_proj(0,0) = 2.0f/(r-l); mat_proj(1,1) = 2.0f/(t-b); mat_proj(2,2) = -2.0f/(f-n); mat_proj(0,3) = -(r+l)/(r-l); mat_proj(1,3) = -(t+b)/(t-b); mat_proj(2,3) = -(f+n)/(f-n); mat_proj(3,3) = 1.0f;
}

void scroll_callback(GLFWwindow* w, double xo, double yo) { camera_zoom += (float)yo * 0.1f; }

void key_callback(GLFWwindow* w, int key, int sc, int action, int mods) {
    if (action != GLFW_PRESS) return;
    if (key == GLFW_KEY_R) run_solver = !run_solver;
    if (key == GLFW_KEY_S && !mesh_curr.vertices.empty()) mesh_curr.saveOFF(input_filename.substr(0, input_filename.find_last_of('.')) + "_deformed.off");
    if (key == GLFW_KEY_ESCAPE || key == GLFW_KEY_Z) reset_lim();
    if (key >= GLFW_KEY_1 && key <= GLFW_KEY_4) { current_energy = (key == GLFW_KEY_4) ? 4 : (key - GLFW_KEY_1); reset_lim(); }
    if (key == GLFW_KEY_P && selected_handle != -1) { int vi = handles[selected_handle].v_idx; if (fixed_vertices.count(vi)) fixed_vertices.erase(vi); else fixed_vertices.insert(vi); }
    if (key == GLFW_KEY_B) fix_boundary = !fix_boundary;
    if (key == GLFW_KEY_L) show_labels = !show_labels;
    if (key == GLFW_KEY_W) show_wireframe = !show_wireframe;
}

void mouse_button_callback(GLFWwindow* w, int button, int action, int mods) {
    if (button == GLFW_MOUSE_BUTTON_LEFT) {
        if (action == GLFW_PRESS) {
            double x, y; glfwGetCursorPos(w, &x, &y); int winW, winH; glfwGetWindowSize(w, &winW, &winH);
            Eigen::Vector4f vp(0, 0, (float)winW, (float)winH); Eigen::Matrix4f mv = mat_view * mat_model;
            active_handle = -1;
            for (int i = 0; i < (int)handles.size(); ++i) {
                if ((Eigen::Vector2f((float)x, (float)winH-(float)y) - igl::project({(float)handles[i].target_pos.x, (float)handles[i].target_pos.y, (float)handles[i].target_pos.z}, mv, mat_proj, vp).head<2>()).norm() < 10) { active_handle = selected_handle = i; return; }
            }
            int best_v = -1; float min_d = 20;
            for (int i = 0; i < (int)mesh_curr.vertices.size(); ++i) {
                float d = (Eigen::Vector2f((float)x, (float)winH-(float)y) - igl::project({(float)mesh_curr.vertices[i].x, (float)mesh_curr.vertices[i].y, (float)mesh_curr.vertices[i].z}, mv, mat_proj, vp).head<2>()).norm();
                if (d < min_d) { min_d = d; best_v = i; }
            }
            if (best_v != -1) {
                bool exists = false; for(int i=0; i<(int)handles.size(); ++i) if(handles[i].v_idx == best_v) { active_handle = selected_handle = i; exists = true; break; }
                if(!exists) { handles.push_back({best_v, mesh_curr.vertices[best_v]}); active_handle = selected_handle = (int)handles.size() - 1; }
            }
        } else active_handle = -1;
    } else if (button == GLFW_MOUSE_BUTTON_RIGHT) {
        if (action == GLFW_PRESS) { is_panning = true; glfwGetCursorPos(w, &last_mouse_x, &last_mouse_y); }
        else is_panning = false;
    }
}

void cursor_pos_callback(GLFWwindow* w, double x, double y) {
    if (active_handle != -1) {
        int winW, winH; glfwGetWindowSize(w, &winW, &winH); Eigen::Vector4f vp(0, 0, (float)winW, (float)winH); Eigen::Matrix4f mv = mat_view * mat_model;
        Eigen::Vector3f s = igl::project({(float)handles[active_handle].target_pos.x, (float)handles[active_handle].target_pos.y, (float)handles[active_handle].target_pos.z}, mv, mat_proj, vp);
        Eigen::Vector3f world = igl::unproject(Eigen::Vector3f((float)x, (float)winH-(float)y, s.z()), mv, mat_proj, vp);
        handles[active_handle].target_pos = {world.x(), world.y(), world.z()};
    } else if (is_panning) {
        camera_pan.x() += (float)(x - last_mouse_x) * 0.005f; camera_pan.y() -= (float)(y - last_mouse_y) * 0.005f; last_mouse_x = x; last_mouse_y = y;
    }
}

int main(int argc, char** argv) {
    if (!glfwInit() || argc < 2) return -1;
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3); glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 2);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE); glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GL_TRUE);
    window = glfwCreateWindow(1280, 720, "LIM Viewer", NULL, NULL);
    glfwMakeContextCurrent(window); glewExperimental = GL_TRUE; glewInit();
    init_rendering();

    input_filename = argv[1]; Eigen::MatrixXd TempV; Eigen::MatrixXi TempF;
    if (igl::readOBJ(input_filename, TempV, TempF)) {
        mesh_orig.vertices.resize(TempV.rows()); for(int i=0; i<TempV.rows(); ++i) mesh_orig.vertices[i] = {TempV(i,0), TempV(i,1), TempV(i,2)};
        mesh_orig.verts_per_element = (int)TempF.cols(); mesh_orig.elements.resize(TempF.size());
        for(int i=0; i<TempF.rows(); ++i) for(int j=0; j<TempF.cols(); ++j) mesh_orig.elements[i * mesh_orig.verts_per_element + j] = TempF(i, j);
        reset_lim();
    }

    glfwSetMouseButtonCallback(window, mouse_button_callback); glfwSetCursorPosCallback(window, cursor_pos_callback);
    glfwSetScrollCallback(window, scroll_callback); glfwSetKeyCallback(window, key_callback);

    while (!glfwWindowShouldClose(window)) {
        glfwPollEvents(); update_matrices();
        if (run_solver && deformation) {
            std::map<int, Point> t; for(auto& h : handles) t[h.v_idx] = h.target_pos;
            for(int fv : fixed_vertices) t[fv] = mesh_curr.vertices[fv];
            auto res = deformation->deform(t, 1, fix_boundary);
            if (res.valid) mesh_curr = res.mesh;
        }

        int w, h; glfwGetFramebufferSize(window, &w, &h);
        glViewport(0, 0, w, h); glClearColor(0.2f, 0.2f, 0.2f, 1.0f); glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        glUseProgram(shaderProgram);
        Eigen::Matrix4f mv = mat_view * mat_model;
        glUniformMatrix4fv(uniModel, 1, GL_FALSE, mv.data()); glUniformMatrix4fv(uniProj, 1, GL_FALSE, mat_proj.data());
        glBindVertexArray(vao);

        render_mesh(mesh_curr, show_wireframe);
        if (show_labels) render_labels(mesh_curr, mv, mat_proj, {0, 0, (float)w, (float)h}, w, h);
        render_handles(mesh_curr, handles, fixed_vertices, selected_handle, fix_boundary, deformation);

        glfwSwapBuffers(window);
    }
    glfwTerminate(); return 0;
}
