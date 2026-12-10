<script setup>
import { computed } from "vue";
const props = defineProps({
  values: { type: Array, default: () => [] },
  color: { default: "#0891b2" },
  height: { default: 44 },
});
const points = computed(() => {
  const values = props.values.filter(Number.isFinite);
  if (values.length < 2) return "";
  const high = Math.max(...values, 1);
  return values
    .map(
      (v, i) =>
        `${(i / (values.length - 1)) * 240},${props.height - 4 - (v / high) * (props.height - 10)}`,
    )
    .join(" ");
});
</script>
<template>
  <svg
    class="sparkline"
    viewBox="0 0 240 50"
    preserveAspectRatio="none"
    aria-hidden="true"
  >
    <path d="M0 49H240" stroke="var(--line)" />
    <polygon
      v-if="points"
      :points="`0,50 ${points} 240,50`"
      :fill="color"
      opacity=".08"
    />
    <polyline
      v-if="points"
      :points="points"
      fill="none"
      :stroke="color"
      stroke-width="1.8"
      vector-effect="non-scaling-stroke"
    />
  </svg>
</template>
