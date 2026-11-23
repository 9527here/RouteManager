ARG GENIE_BASE_IMAGE=geniesim3:restored-0915
FROM ${GENIE_BASE_IMAGE}
# 仅补充 CPU 场景编译依赖；不启动 Kit，也不更改原容器或宿主 Isaac 环境。
RUN /usr/bin/python3 -m pip install --break-system-packages --no-cache-dir \
    'numpy<2' 'numba==0.61.2' 'scikit-learn==1.7.2' 'colorama==0.4.6' \
    'transforms3d==0.4.2' 'mitsuba==3.7.1' 'jaxtyping==0.3.2' 'pygraphviz==1.14'
ENTRYPOINT ["/usr/bin/python3"]
