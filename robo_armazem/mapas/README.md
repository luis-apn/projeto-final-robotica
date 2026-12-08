# Mapas do armazém

O `localizacao.launch.py` procura por padrão `armazem.yaml` (e o `armazem.pgm` que ele referencia) nesta pasta.

Para gerar o mapa, siga o passo 2 do [README do pacote](../README.md#2-gerar-o-mapa-uma-vez). Em resumo:

```bash
ros2 run nav2_map_server map_saver_cli -f ~/Robotica/projeto-final/robo_armazem/mapas/armazem
cd ~/robotica_ws && colcon build --symlink-install --packages-select robo_armazem
```

Este README existe para a pasta não ficar vazia. Sem ele o `install(DIRECTORY mapas)` do `CMakeLists.txt` falharia antes do primeiro mapa.
