# 🎬 GIFs do projeto

Coloque aqui os GIFs que aparecem no README principal. Os nomes abaixo já estão referenciados lá. Se salvar com esses nomes, eles aparecem sozinhos.

| Arquivo | O que mostrar |
|---|---|
| `robo-no-armazem.gif` | O `my_robot` se movendo pelo armazém no Gazebo (aparece no topo do README) |
| `robo-no-mapa.gif` | O mapa no RViz com o robô se movendo (aparece na seção da Frente 2, navegação) |

## Dicas para gravar

- **Linux:** [Peek](https://github.com/phw/peek) grava direto em GIF. Ou grave com o OBS e converta.
- **Converter vídeo em GIF leve** (o GitHub engasga com GIF acima de ~10 MB):

```bash
ffmpeg -i video.mp4 -vf "fps=12,scale=800:-1:flags=lanczos,split[s0][s1];[s0]palettegen[p];[s1][p]paletteuse" -loop 0 saida.gif
```

- Acelere trechos chatos com `setpts=0.5*PTS` no filtro do ffmpeg (o robô anda a 0,5 m/s, ninguém merece esperar).
