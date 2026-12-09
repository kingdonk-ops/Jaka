#pragma once
#include <cstddef>
typedef unsigned int GLuint; typedef int GLint; typedef unsigned int GLenum; typedef int GLsizei; typedef long GLsizeiptr; typedef float GLfloat; typedef unsigned char GLboolean; typedef char GLchar; typedef unsigned int GLbitfield;
enum { GL_ARRAY_BUFFER=1, GL_STATIC_DRAW, GL_DYNAMIC_DRAW, GL_FLOAT, GL_FALSE=0, GL_TRIANGLES=4, GL_VERTEX_SHADER=10, GL_FRAGMENT_SHADER, GL_COMPILE_STATUS, GL_LINK_STATUS, GL_RENDERBUFFER, GL_DEPTH_COMPONENT24, GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, GL_DEPTH_ATTACHMENT, GL_COLOR_BUFFER_BIT, GL_DEPTH_BUFFER_BIT, GL_DEPTH_TEST, GL_CULL_FACE, GL_BACK, GL_CCW, GL_RGBA8=0x8058, GL_BLEND=0x0BE2, GL_ONE=1, GL_ONE_MINUS_SRC_ALPHA=0x0303, GL_TRUE=1, GL_SRGB8_ALPHA8=0x8C43 };
void glGenVertexArrays(GLsizei, GLuint*); void glGenBuffers(GLsizei, GLuint*); void glBindVertexArray(GLuint); void glBindBuffer(GLenum, GLuint);
void glBufferData(GLenum, GLsizeiptr, const void*, GLenum); void glEnableVertexAttribArray(GLuint); void glVertexAttribPointer(GLuint, GLint, GLenum, GLboolean, GLsizei, const void*);
GLuint glCreateShader(GLenum); void glShaderSource(GLuint, GLsizei, const GLchar* const*, const GLint*); void glCompileShader(GLuint); void glGetShaderiv(GLuint, GLenum, GLint*);
void glGetShaderInfoLog(GLuint, GLsizei, GLsizei*, GLchar*); GLuint glCreateProgram(); void glAttachShader(GLuint, GLuint); void glLinkProgram(GLuint); void glGetProgramiv(GLuint, GLenum, GLint*);
void glGetProgramInfoLog(GLuint, GLsizei, GLsizei*, GLchar*); GLint glGetUniformLocation(GLuint, const GLchar*); void glUniformMatrix4fv(GLint, GLsizei, GLboolean, const GLfloat*);
void glUniform4f(GLint, GLfloat, GLfloat, GLfloat, GLfloat); void glUniform1f(GLint, GLfloat); void glDrawArrays(GLenum, GLint, GLsizei); void glGenRenderbuffers(GLsizei, GLuint*);
void glBindRenderbuffer(GLenum, GLuint); void glRenderbufferStorage(GLenum, GLenum, GLsizei, GLsizei); void glGenFramebuffers(GLsizei, GLuint*); void glUseProgram(GLuint);
void glBindFramebuffer(GLenum, GLuint); void glFramebufferTexture2D(GLenum, GLenum, GLenum, GLuint, GLint); void glFramebufferRenderbuffer(GLenum, GLenum, GLenum, GLuint);
void glViewport(GLint, GLint, GLsizei, GLsizei); void glClearColor(GLfloat, GLfloat, GLfloat, GLfloat); void glClear(GLbitfield); void glEnable(GLenum); void glDisable(GLenum); void glCullFace(GLenum); void glFrontFace(GLenum);
void glBlendFunc(GLenum, GLenum); void glDepthMask(GLboolean); void glUniform3f(GLint, GLfloat, GLfloat, GLfloat);
